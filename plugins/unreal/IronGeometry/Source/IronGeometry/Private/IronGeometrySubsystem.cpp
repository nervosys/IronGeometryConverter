// Copyright Nervosys. Licensed under MIT OR Apache-2.0.

#include "IronGeometrySubsystem.h"

#include "Dom/JsonObject.h"
#include "HAL/PlatformProcess.h"
#include "Interfaces/IPluginManager.h"
#include "Misc/Paths.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"
#include "Serialization/JsonWriter.h"

DEFINE_LOG_CATEGORY_STATIC(LogIronGeometry, Log, All);

// The C ABI, declared here rather than included, so this file compiles whether
// or not the header has been staged into ThirdParty yet. The signatures must
// match irongeometry.h exactly; they are small and stable by design.
extern "C"
{
    typedef struct IronWorld IronWorld;
    typedef const char* (*FnVersion)();
    typedef IronWorld* (*FnWorldNew)();
    typedef void (*FnWorldFree)(IronWorld*);
    typedef void (*FnStringFree)(char*);
    typedef char* (*FnCall)(IronWorld*, const char*);
    typedef char* (*FnDescribe)(IronWorld*);
}

namespace
{
    FnVersion IronVersion = nullptr;
    FnWorldNew IronWorldNew = nullptr;
    FnWorldFree IronWorldFree = nullptr;
    FnStringFree IronStringFree = nullptr;
    FnCall IronCall = nullptr;
    FnDescribe IronDescribe = nullptr;

    /** Where the shared library is expected to sit. */
    FString LibraryPath()
    {
        const FString Name =
#if PLATFORM_WINDOWS
            TEXT("irongeometry.dll");
#elif PLATFORM_MAC
            TEXT("libirongeometry.dylib");
#else
            TEXT("libirongeometry.so");
#endif

        // Beside the module's own binaries first, which is where the staged
        // RuntimeDependency lands in both an editor and a packaged build.
        const FString Binaries = FPaths::Combine(
            FPlatformProcess::BaseDir(), Name);
        if (FPaths::FileExists(Binaries))
        {
            return Binaries;
        }

        if (const TSharedPtr<IPlugin> Plugin = IPluginManager::Get().FindPlugin(TEXT("IronGeometry")))
        {
            const FString Staged = FPaths::Combine(
                Plugin->GetBaseDir(), TEXT("ThirdParty"), TEXT("IronGeometry"),
                TEXT("lib"), FPlatformProcess::GetBinariesSubdirectory(), Name);
            if (FPaths::FileExists(Staged))
            {
                return Staged;
            }
        }

        // Fall through to the loader's own search path.
        return Name;
    }

    /** Read a string the engine returned, then release it.
     *
     *  Released with the engine's own deallocator, never with `free`: on
     *  Windows the module and the library may use different heaps, and the
     *  corruption from mixing them surfaces somewhere unrelated much later.
     */
    FString TakeString(char* Raw)
    {
        if (Raw == nullptr)
        {
            return FString();
        }
        FString Result = UTF8_TO_TCHAR(Raw);
        if (IronStringFree != nullptr)
        {
            IronStringFree(Raw);
        }
        return Result;
    }

    TSharedPtr<FJsonObject> ParseObject(const FString& Json)
    {
        TSharedPtr<FJsonObject> Object;
        const TSharedRef<TJsonReader<>> Reader = TJsonReaderFactory<>::Create(Json);
        return FJsonSerializer::Deserialize(Reader, Object) ? Object : nullptr;
    }
}

void UIronGeometrySubsystem::Initialize(FSubsystemCollectionBase& Collection)
{
    Super::Initialize(Collection);

    const FString Path = LibraryPath();
    LibraryHandle = FPlatformProcess::GetDllHandle(*Path);
    if (LibraryHandle == nullptr)
    {
        // A warning, not an error: the editor must still start. Every entry
        // point below reports the same thing, so a user who tries to use it
        // learns why rather than seeing nothing happen.
        UE_LOG(LogIronGeometry, Warning,
            TEXT("could not load the IronGeometry library from '%s'. Build it with "
                 "`cargo build --release -p iron-ffi` and stage it into "
                 "Plugins/IronGeometry/ThirdParty/IronGeometry/lib."), *Path);
        return;
    }

    IronVersion = reinterpret_cast<FnVersion>(FPlatformProcess::GetDllExport(LibraryHandle, TEXT("iron_version")));
    IronWorldNew = reinterpret_cast<FnWorldNew>(FPlatformProcess::GetDllExport(LibraryHandle, TEXT("iron_world_new")));
    IronWorldFree = reinterpret_cast<FnWorldFree>(FPlatformProcess::GetDllExport(LibraryHandle, TEXT("iron_world_free")));
    IronStringFree = reinterpret_cast<FnStringFree>(FPlatformProcess::GetDllExport(LibraryHandle, TEXT("iron_string_free")));
    IronCall = reinterpret_cast<FnCall>(FPlatformProcess::GetDllExport(LibraryHandle, TEXT("iron_call")));
    IronDescribe = reinterpret_cast<FnDescribe>(FPlatformProcess::GetDllExport(LibraryHandle, TEXT("iron_describe")));

    if (IronWorldNew == nullptr || IronCall == nullptr || IronStringFree == nullptr)
    {
        UE_LOG(LogIronGeometry, Error,
            TEXT("the IronGeometry library loaded but does not export the expected symbols; "
                 "it is probably a different version."));
        return;
    }

    World = IronWorldNew();
    UE_LOG(LogIronGeometry, Log, TEXT("IronGeometry %s ready"), *GetEngineVersion());
}

void UIronGeometrySubsystem::Deinitialize()
{
    if (World != nullptr && IronWorldFree != nullptr)
    {
        IronWorldFree(static_cast<IronWorld*>(World));
        World = nullptr;
    }
    if (LibraryHandle != nullptr)
    {
        FPlatformProcess::FreeDllHandle(LibraryHandle);
        LibraryHandle = nullptr;
    }
    Super::Deinitialize();
}

bool UIronGeometrySubsystem::IsAvailable() const
{
    return World != nullptr;
}

FString UIronGeometrySubsystem::GetEngineVersion() const
{
    return IronVersion != nullptr ? FString(UTF8_TO_TCHAR(IronVersion())) : FString();
}

FString UIronGeometrySubsystem::Request(const FString& RequestJson) const
{
    if (World == nullptr || IronCall == nullptr)
    {
        return TEXT("{\"error\":{\"message\":\"the IronGeometry library is not loaded\"}}");
    }
    const FTCHARToUTF8 Encoded(*RequestJson);
    return TakeString(IronCall(static_cast<IronWorld*>(World), Encoded.Get()));
}

FIronGeometryResult UIronGeometrySubsystem::ParseResponse(const FString& ResponseJson)
{
    FIronGeometryResult Result;
    Result.RawJson = ResponseJson;

    const TSharedPtr<FJsonObject> Root = ParseObject(ResponseJson);
    if (!Root.IsValid())
    {
        Result.Message = TEXT("the engine returned something that is not JSON");
        return Result;
    }

    const TSharedPtr<FJsonObject>* Error = nullptr;
    if (Root->TryGetObjectField(TEXT("error"), Error))
    {
        (*Error)->TryGetStringField(TEXT("message"), Result.Message);
        return Result;
    }

    const TSharedPtr<FJsonObject>* Payload = nullptr;
    if (!Root->TryGetObjectField(TEXT("result"), Payload))
    {
        Result.Message = TEXT("the engine returned no result");
        return Result;
    }

    FString Status;
    (*Payload)->TryGetStringField(TEXT("status"), Status);
    Result.bSucceeded = Status == TEXT("ok");
    (*Payload)->TryGetBoolField(TEXT("recoverable"), Result.bRecoverable);

    // The human-readable text lives in MCP's `content` array.
    const TArray<TSharedPtr<FJsonValue>>* Content = nullptr;
    if ((*Payload)->TryGetArrayField(TEXT("content"), Content) && Content->Num() > 0)
    {
        if (const TSharedPtr<FJsonObject> First = (*Content)[0]->AsObject())
        {
            First->TryGetStringField(TEXT("text"), Result.Message);
        }
    }

    const TSharedPtr<FJsonObject>* Data = nullptr;
    if ((*Payload)->TryGetObjectField(TEXT("data"), Data))
    {
        const TArray<TSharedPtr<FJsonValue>>* Warnings = nullptr;
        if ((*Data)->TryGetArrayField(TEXT("warnings"), Warnings))
        {
            for (const TSharedPtr<FJsonValue>& Warning : *Warnings)
            {
                Result.Warnings.Add(Warning->AsString());
            }
        }
    }

    return Result;
}

FIronGeometryResult UIronGeometrySubsystem::ExecuteJson(const FString& Operation, const FString& ArgumentsJson)
{
    const FString Arguments = ArgumentsJson.IsEmpty() ? TEXT("{}") : ArgumentsJson;
    const FString RequestJson = FString::Printf(
        TEXT("{\"name\":\"%s\",\"arguments\":%s}"), *Operation, *Arguments);
    return ParseResponse(Request(RequestJson));
}

FIronGeometryResult UIronGeometrySubsystem::ImportForUnreal(const FString& SourcePath, EIronGeometryPurpose Purpose)
{
    // Read first, letting the file declare its own units where it can.
    FString Escaped = SourcePath;
    Escaped.ReplaceInline(TEXT("\\"), TEXT("/"));
    FIronGeometryResult Result = ExecuteJson(
        TEXT("import"), FString::Printf(TEXT("{\"path\":\"%s\"}"), *Escaped));
    if (!Result.bSucceeded)
    {
        return Result;
    }
    FString Summary = Result.Message;

    // Repair for the intended use.
    const TCHAR* Target =
        Purpose == EIronGeometryPurpose::Collision ? TEXT("simulation")
        : Purpose == EIronGeometryPurpose::Rendering ? TEXT("rendering")
        : TEXT("faithful");
    const FIronGeometryResult Prepared = ExecuteJson(
        TEXT("prepare_for"), FString::Printf(TEXT("{\"target\":\"%s\"}"), Target));
    if (Prepared.bSucceeded && !Prepared.Message.IsEmpty())
    {
        Summary += TEXT(" | ") + Prepared.Message;
    }

    // Then into Unreal's convention. This converts the units, rotates the axes
    // and reverses triangle winding — all three together, because doing any two
    // of them is what produces a mirrored, inside-out model.
    const FIronGeometryResult Converted = ExecuteJson(
        TEXT("convert_frame"), TEXT("{\"frame\":\"unreal\"}"));
    if (Converted.bSucceeded && !Converted.Message.IsEmpty())
    {
        Summary += TEXT(" | ") + Converted.Message;
    }

    Result.Message = Summary;
    return Result;
}

FIronGeometryResult UIronGeometrySubsystem::ExportFromUnreal(const FString& DestinationPath, const FString& TargetFrame)
{
    const FString Frame = TargetFrame.IsEmpty() ? TEXT("gltf") : TargetFrame;
    const FIronGeometryResult Converted = ExecuteJson(
        TEXT("convert_frame"), FString::Printf(TEXT("{\"frame\":\"%s\"}"), *Frame));
    if (!Converted.bSucceeded)
    {
        return Converted;
    }

    FString Escaped = DestinationPath;
    Escaped.ReplaceInline(TEXT("\\"), TEXT("/"));
    return ExecuteJson(TEXT("export"), FString::Printf(TEXT("{\"path\":\"%s\"}"), *Escaped));
}

FIronGeometryResult UIronGeometrySubsystem::Describe()
{
    return ExecuteJson(TEXT("describe"), TEXT("{}"));
}

FIronGeometryResult UIronGeometrySubsystem::WriteTiledArchive(const FString& DestinationPath, int32 FacesPerTile)
{
    FString Escaped = DestinationPath;
    Escaped.ReplaceInline(TEXT("\\"), TEXT("/"));
    return ExecuteJson(
        TEXT("tile"),
        FString::Printf(TEXT("{\"path\":\"%s\",\"faces_per_tile\":%d}"), *Escaped, FacesPerTile));
}

bool UIronGeometrySubsystem::Undo()
{
    const TSharedPtr<FJsonObject> Root = ParseObject(Request(TEXT("{\"method\":\"undo\"}")));
    if (!Root.IsValid())
    {
        return false;
    }
    const TSharedPtr<FJsonObject>* Payload = nullptr;
    bool bUndone = false;
    if (Root->TryGetObjectField(TEXT("result"), Payload))
    {
        (*Payload)->TryGetBoolField(TEXT("undone"), bUndone);
    }
    return bUndone;
}

FString UIronGeometrySubsystem::DescribeOperations()
{
    if (World == nullptr || IronDescribe == nullptr)
    {
        return TEXT("{}");
    }
    return TakeString(IronDescribe(static_cast<IronWorld*>(World)));
}
