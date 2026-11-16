// Copyright Nervosys. Licensed under MIT OR Apache-2.0.
//
// IronGeometryConverter for Unreal Engine.
//
// What this is for
// ----------------
// Getting CAD and scanned geometry into Unreal with the three conversions that
// otherwise go wrong, done together and reported:
//
//   * Units. A STEP part is millimetres; Unreal is centimetres. A part imported
//     without the conversion is ten times too large.
//   * Handedness. Unreal is left-handed and almost everything else is not.
//     Converting the axes without reversing triangle winding produces a model
//     that renders black and whose collision normals point inward.
//   * Topology. A collision mesh needs to be closed and outward-facing to have
//     a volume; an unwelded STL has neither.
//
// Design
// ------
// One blueprint-callable entry point per task, each of which is a thin call
// into the engine's single JSON door. Adding an operation to the engine's
// ontology makes it reachable through ExecuteJson without touching this file.

#pragma once

#include "CoreMinimal.h"
#include "Subsystems/EngineSubsystem.h"

#include "IronGeometryConverterSubsystem.generated.h"

/** What a conversion produced, and what it cost. */
USTRUCT(BlueprintType)
struct IRONGEOMETRYCONVERTER_API FIronGeometryConverterResult
{
    GENERATED_BODY()

    /** Whether the operation succeeded. */
    UPROPERTY(BlueprintReadOnly, Category = "IronGeometryConverter")
    bool bSucceeded = false;

    /**
     * Whether a failure can be fixed by asking for something different.
     *
     * The engine distinguishes a refusal — which means change the request —
     * from a failure, which means stop. Preserving that here is what lets a
     * blueprint retry sensibly instead of looping.
     */
    UPROPERTY(BlueprintReadOnly, Category = "IronGeometryConverter")
    bool bRecoverable = false;

    /** What happened, in one sentence, suitable for a notification. */
    UPROPERTY(BlueprintReadOnly, Category = "IronGeometryConverter")
    FString Message;

    /** Anything the conversion could not carry into the chosen format. */
    UPROPERTY(BlueprintReadOnly, Category = "IronGeometryConverter")
    TArray<FString> Warnings;

    /** The raw JSON response, for callers that want the structured data. */
    UPROPERTY(BlueprintReadOnly, Category = "IronGeometryConverter")
    FString RawJson;
};

/** How the geometry will be used, which decides what is done to it. */
UENUM(BlueprintType)
enum class EIronGeometryConverterPurpose : uint8
{
    /** Triangulate and generate smooth normals. */
    Rendering UMETA(DisplayName = "Rendering"),
    /** Weld, repair, separate bodies and orient outward — what collision needs. */
    Collision UMETA(DisplayName = "Collision and physics"),
    /** Change nothing; only check that the geometry is sound. */
    Faithful UMETA(DisplayName = "Leave it alone"),
};

/**
 * The engine, as an editor subsystem.
 *
 * One instance per editor session, holding one document. Not thread-safe; call
 * it from the game thread, or hold your own lock.
 */
UCLASS()
class IRONGEOMETRYCONVERTER_API UIronGeometryConverterSubsystem : public UEngineSubsystem
{
    GENERATED_BODY()

public:
    virtual void Initialize(FSubsystemCollectionBase& Collection) override;
    virtual void Deinitialize() override;

    /** Whether the engine library loaded. */
    UFUNCTION(BlueprintPure, Category = "IronGeometryConverter")
    bool IsAvailable() const;

    /** The engine's version, or an empty string if it did not load. */
    UFUNCTION(BlueprintPure, Category = "IronGeometryConverter")
    FString GetEngineVersion() const;

    /**
     * Read a file and convert it into Unreal's convention.
     *
     * Units, axes and winding are all converted together. `Purpose` decides
     * what repair is applied; use Collision for anything that will be simulated.
     */
    UFUNCTION(BlueprintCallable, Category = "IronGeometryConverter")
    FIronGeometryConverterResult ImportForUnreal(const FString& SourcePath, EIronGeometryConverterPurpose Purpose);

    /**
     * Write the current document to a file, converting out of Unreal's
     * convention into whatever the target expects.
     */
    UFUNCTION(BlueprintCallable, Category = "IronGeometryConverter")
    FIronGeometryConverterResult ExportFromUnreal(const FString& DestinationPath, const FString& TargetFrame);

    /**
     * Report the current document's contents and whether its geometry is sound.
     */
    UFUNCTION(BlueprintCallable, Category = "IronGeometryConverter")
    FIronGeometryConverterResult Describe();

    /**
     * Split the document into independently loadable tiles.
     *
     * The route for models too large to hold: the resulting archive is read a
     * region at a time rather than all at once.
     */
    UFUNCTION(BlueprintCallable, Category = "IronGeometryConverter")
    FIronGeometryConverterResult WriteTiledArchive(const FString& DestinationPath, int32 FacesPerTile = 8192);

    /** Undo the last change. */
    UFUNCTION(BlueprintCallable, Category = "IronGeometryConverter")
    bool Undo();

    /**
     * Run any operation the engine offers, by name, with JSON arguments.
     *
     * The general door. Every operation in the engine's ontology is reachable
     * here, including ones added after this plugin was written — which is why
     * there is no per-operation binding above beyond the common tasks.
     *
     * Call DescribeOperations to find out what is available.
     */
    UFUNCTION(BlueprintCallable, Category = "IronGeometryConverter")
    FIronGeometryConverterResult ExecuteJson(const FString& Operation, const FString& ArgumentsJson);

    /**
     * The engine's ontology, as JSON: every operation with its arguments,
     * preconditions and effects.
     */
    UFUNCTION(BlueprintCallable, Category = "IronGeometryConverter")
    FString DescribeOperations();

private:
    /** Send a raw request object and return the raw response. */
    FString Request(const FString& RequestJson) const;

    /** Turn a raw response into the structured result blueprints see. */
    static FIronGeometryConverterResult ParseResponse(const FString& ResponseJson);

    /** The opaque world handle, or null if the library did not load. */
    void* World = nullptr;

    /** The dynamically loaded library handle. */
    void* LibraryHandle = nullptr;
};
