/*
 * A C program that uses IronGeometryConverter exactly as a host plugin does.
 *
 * Why this exists
 * ---------------
 * The Rust tests in lib.rs exercise the entry points from inside Rust, which
 * proves the logic but not the *interface*: a header whose signatures have
 * drifted from the implementation still compiles on the Rust side and fails at
 * the link, in someone else's build, months later.
 *
 * This compiles against the published header, links against the built library,
 * and does what every plugin does — create a world, ask what it can do, call an
 * operation, read the result, free everything.
 *
 * Build and run (from the repository root):
 *
 *   cargo build --release -p iron-ffi
 *   clang -I crates/iron-ffi/include crates/iron-ffi/examples/abi_smoke.c \
 *         -L target/release -lirongeometryconverter -o abi_smoke
 *   ./abi_smoke
 *
 * On Windows, link against irongeometryconverter.dll.lib and put the DLL on the PATH.
 */

#include "irongeometryconverter.h"

#include <stdio.h>
#include <string.h>

static int failures = 0;

static void check(int condition, const char *what)
{
    if (condition)
    {
        printf("  ok    %s\n", what);
    }
    else
    {
        printf("  FAIL  %s\n", what);
        failures++;
    }
}

/* Call one operation and report whether the response contains `expect`. */
static int call_contains(IronWorld *world, const char *request, const char *expect)
{
    char *response = iron_call(world, request);
    if (response == NULL)
    {
        return 0;
    }
    int found = strstr(response, expect) != NULL;
    if (!found)
    {
        printf("        response was: %.200s\n", response);
    }
    iron_string_free(response);
    return found;
}

int main(void)
{
    printf("IronGeometryConverter C ABI smoke test\n");
    printf("  engine version: %s\n", iron_version());

    /* A sandboxed world, so this test cannot touch the filesystem. */
    IronWorld *world = iron_world_new_sandboxed();
    check(world != NULL, "a world can be created");
    if (world == NULL)
    {
        return 1;
    }

    /* Discovery: what can this world do? */
    char *ontology = iron_describe(world);
    check(ontology != NULL, "the ontology can be fetched");
    if (ontology != NULL)
    {
        check(strstr(ontology, "\"irongeometryconverter\"") != NULL,
              "the ontology names the engine");
        check(strstr(ontology, "add_primitive") != NULL,
              "the ontology lists add_primitive");
        /* A sandboxed world must not advertise what it will always refuse. */
        check(strstr(ontology, "\"name\":\"import\"") == NULL,
              "a sandboxed world omits the file operations");
        iron_string_free(ontology);
    }

    /* The short request form, which is what a plugin actually writes. */
    check(call_contains(world,
                        "{\"name\":\"add_primitive\","
                        "\"arguments\":{\"shape\":\"box\",\"size\":[2,3,4]}}",
                        "\"status\":\"ok\""),
          "a primitive can be created");

    check(call_contains(world,
                        "{\"name\":\"measure\",\"arguments\":{\"mesh\":1}}",
                        "\"volume\":24"),
          "a 2x3x4 box measures 24");

    /* A refusal must be marked recoverable, so a host can tell "fix the
       arguments" from "stop". */
    check(call_contains(world,
                        "{\"name\":\"add_primitive\","
                        "\"arguments\":{\"shape\":\"box\",\"size\":[-1,1,1]}}",
                        "\"recoverable\":true"),
          "an out-of-range argument is refused, recoverably");

    /* The full JSON-RPC envelope must work too. */
    check(call_contains(world, "{\"method\":\"tools/list\"}", "inputSchema"),
          "tools/list returns JSON Schema");

    check(call_contains(world, "{\"method\":\"undo\"}", "\"undone\":true"),
          "undo works over the ABI");

    /* Malformed input must produce an error, not a crash. */
    check(call_contains(world, "{not json", "malformed"),
          "malformed JSON is reported rather than fatal");

    /* Null arguments are accepted and ignored, which is what a host's error
       path does constantly. */
    iron_string_free(NULL);
    iron_world_free(NULL);
    printf("  ok    freeing null is harmless\n");

    iron_world_free(world);

    printf("%s (%d failure%s)\n", failures == 0 ? "PASSED" : "FAILED",
           failures, failures == 1 ? "" : "s");
    return failures == 0 ? 0 : 1;
}
