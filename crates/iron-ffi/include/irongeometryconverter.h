/*
 * IronGeometryConverter — C ABI
 *
 * One door. Every operation the engine offers is reached through iron_call(),
 * which takes a JSON request and returns a JSON response. Ask iron_describe()
 * what those operations are; the answer is generated from the engine's own
 * ontology, so it is never out of date.
 *
 * Threading
 *   An IronWorld is not internally synchronised. One world per thread, or your
 *   own lock around it. Separate worlds share nothing.
 *
 * Memory
 *   Every char* this library returns must be released with iron_string_free().
 *   Do not use free(): on Windows the host and the library may use different
 *   heaps, and the resulting corruption surfaces somewhere unrelated much later.
 *
 * Errors
 *   Nothing here aborts, and nothing unwinds into your stack. A failure — including
 *   a bug inside the engine — comes back as a JSON object with an "error" member.
 *
 * Example
 *
 *   IronWorld *w = iron_world_new();
 *   char *r = iron_call(w,
 *       "{\"name\":\"import\",\"arguments\":{\"path\":\"bracket.step\"}}");
 *   printf("%s\n", r);
 *   iron_string_free(r);
 *   iron_world_free(w);
 */

#ifndef IRONGEOMETRYCONVERTER_H
#define IRONGEOMETRYCONVERTER_H

#ifdef __cplusplus
extern "C" {
#endif

/* An opaque handle to a live document. */
typedef struct IronWorld IronWorld;

/*
 * The engine's version, as a static string.
 * Not to be freed.
 */
const char *iron_version(void);

/*
 * Create a world with filesystem access.
 * Returns NULL only if allocation failed. Release with iron_world_free().
 */
IronWorld *iron_world_new(void);

/*
 * Create a world that cannot read or write files.
 *
 * Its ontology omits the file operations entirely rather than listing them and
 * refusing every call, so a host embedding this in an untrusted context
 * advertises only what it will actually permit.
 */
IronWorld *iron_world_new_sandboxed(void);

/*
 * Release a world. NULL is accepted and ignored.
 */
void iron_world_free(IronWorld *world);

/*
 * Release a string returned by this library. NULL is accepted and ignored.
 */
void iron_string_free(char *text);

/*
 * Perform one request.
 *
 * `request` is a NUL-terminated UTF-8 JSON object, in either of two forms:
 *
 *   {"method":"tools/call","params":{"name":OP,"arguments":{...}}}
 *   {"name":OP,"arguments":{...}}                 -- the same thing, shorter
 *
 * Other methods: "describe", "tools/list", "ping", "observe", "undo", "redo",
 * "invariants". ("initialize" exists too, but it is MCP's protocol handshake
 * and reports capabilities rather than geometry; a host wants "describe", or
 * iron_describe().)
 *
 * Returns a JSON response. On success the result carries a "content" array in
 * MCP's shape plus a "data" object of structured values; on refusal or failure
 * it carries "isError" and a "recoverable" flag — recoverable means change the
 * request and try again, non-recoverable means stop.
 *
 * Release the result with iron_string_free(). NULL only if allocation failed.
 */
char *iron_call(IronWorld *world, const char *request);

/*
 * The discovery document: what this world is, what it contains, what it
 * guarantees, and every operation it offers with a JSON Schema for its
 * arguments.
 *
 * A host's first call. Release with iron_string_free().
 */
char *iron_describe(IronWorld *world);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* IRONGEOMETRYCONVERTER_H */
