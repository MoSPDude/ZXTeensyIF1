#ifndef FILE_OPERATIONS_ZX_TEENSY_H
#define FILE_OPERATIONS_ZX_TEENSY_H

#include "HttpTreeZXTeensy.h"

typedef enum : uint8_t {
    FILE_NONE = 0,
    FILE_COPY,
    FILE_MOVE,
    FILE_DELETE
} file_operation_t;
typedef enum {
    FILE_DONE,
    FILE_REPLACE,
    FILE_COPY_TREE,
    FILE_COPY_DATA,
    FILE_DELETE_TREE,
    FILE_ROLLBACK
} file_phase_t;

// Share the filesystem jobs between WebDAV and the local file manager. Each
// step bounds the work to one traversal event or one caller-supplied buffer.
// NOTE: The caller owns the workspace, paths, buffer and media lifetime.
class FileOperationsZXTeensy
{
    public :
        HttpTreeZXTeensy tree;
        FsFile output;

        void close()
        {
            tree.close();
            output.close();
        }

        // Roll back only the destination created by this copy.
        // NOTE: Merged jobs keep completed entries and clean up only a partial file.
        void fail(http_workspace_t& state, bool destinationPresent = true)
        {
            close();
            bool rollback = (((state.phase == FILE_COPY_TREE) ||
                (state.phase == FILE_COPY_DATA)) &&
                (state.ownsDestination || (state.merge && (state.phase == FILE_COPY_DATA))) &&
                destinationPresent);
            state.failed = true;
            state.phase = FILE_DONE;
            if (rollback && tree.begin(&state.tree, state.destinationVolume,
                state.merge ? state.destinationPath : state.destinationRoot, -1))
            {
                state.phase = FILE_ROLLBACK;
            }
        }

        // Stop the operation while allowing destination cleanup to finish.
        void cancel(http_workspace_t& state, bool destinationPresent = true)
        {
            if ((state.phase == FILE_ROLLBACK) && !destinationPresent)
            {
                close();
                state.phase = FILE_DONE;
            } else if ((state.phase != FILE_DONE) && !state.aborted)
            {
                state.aborted = true;
                if (state.phase != FILE_ROLLBACK)
                {
                    fail(state, destinationPresent);
                }
            }
        }

        void disconnect(http_workspace_t& state, FsVolume* volume)
        {
            // Discard handles to removed media without syncing their old metadata
            // through a volume object that may already describe a replacement drive.
            // NOTE: FsFile embeds its FAT/exFAT handle and owns no heap allocation.
            bool destinationWalk = ((state.phase == FILE_ROLLBACK) ||
                (state.phase == FILE_REPLACE));
            if ((destinationWalk ? state.destinationVolume : state.sourceVolume) == volume)
            {
                new (&tree.entry) FsFile;
                new (&tree.directory) FsFile;
            }
            if (state.destinationVolume == volume)
            {
                new (&output) FsFile;
            }
            cancel(state, state.destinationVolume != volume);
        }

        // Use a rename for moves within the same filesystem.
        void startCopy(http_workspace_t& state)
        {
            state.entries = 0;
            state.phase = FILE_COPY_TREE;
            if ((state.operation == FILE_MOVE) &&
                (state.sourceVolume == state.destinationVolume) && !state.contents &&
                (!state.merge || !state.destinationVolume->exists(state.destinationRoot)))
            {
                state.failed = !state.sourceVolume->rename(state.sourcePath,
                    state.destinationRoot);
                state.phase = FILE_DONE;
            } else if (!tree.begin(&state.tree, state.sourceVolume,
                state.sourcePath, state.depth))
            {
                fail(state);
            } else if (state.contents && !tree.entry.isDirectory())
            {
                fail(state);
            }
        }

        void begin(http_workspace_t& state, FsVolume* source, const char* path,
            FsVolume* destination, file_operation_t operation, int depth = -1,
            bool replace = false, bool merge = false, bool contents = false,
            bool overwrite = false)
        {
            close();
            state.sourceVolume = source;
            state.destinationVolume = destination;
            state.sourcePath = path;
            state.operation = operation;
            state.depth = depth;
            state.bytes = 0;
            state.entries = 0;
            state.ignored = 0;
            state.retainedLevel = -1;
            state.failed = false;
            state.aborted = false;
            state.ownsDestination = false;
            state.merge = merge;
            state.contents = contents;
            state.overwrite = overwrite;
            state.ignoredEntry = false;
            state.phase = FILE_DONE;
            if (operation != FILE_NONE)
            {
                snprintf(state.tree.path, MAX_PATH, "%s", path);
                if ((operation == FILE_DELETE) || replace)
                {
                    state.phase = (operation == FILE_DELETE ?
                        FILE_DELETE_TREE : FILE_REPLACE);
                    if (!tree.begin(&state.tree,
                        operation == FILE_DELETE ? source : destination,
                        operation == FILE_DELETE ? path : state.destinationRoot, -1))
                    {
                        fail(state);
                    }
                } else {
                    startCopy(state);
                }
            }
        }

        void step(http_workspace_t& state, uint8_t* buffer, size_t size)
        {
            if (state.phase == FILE_COPY_DATA)
            {
                if (tree.entry.available64() > 0)
                {
                    int count = tree.entry.read(buffer, size);
                    if ((count > 0) && (output.write(buffer, count) == (size_t)count))
                    {
                        state.bytes += count;
                    } else {
                        fail(state);
                    }
                } else if (tree.entry.getError() || !output.sync() || !output.close())
                {
                    fail(state);
                } else {
                    state.phase = FILE_COPY_TREE;
                }
            } else if (state.phase != FILE_DONE)
            {
                http_tree_event_t event = tree.step();
                if ((event == HTTP_TREE_ENTRY) && (state.phase == FILE_COPY_TREE))
                {
                    const char* relative = state.tree.path + state.tree.rootLength;
                    if (*relative == '/')
                    {
                        ++relative;
                    }
                    int length = snprintf(state.destinationPath, MAX_PATH, "%s%s%s",
                        state.destinationRoot,
                        (*relative && strcmp(state.destinationRoot, "/") ? "/" : ""), relative);
                    bool success = ((length > 0) && (length < MAX_PATH));
                    bool created = false;
                    state.ignoredEntry = false;
                    if (success && !(state.contents && (state.tree.level == 0)))
                    {
                        bool exists = state.destinationVolume->exists(state.destinationPath);
                        bool directory = false;
                        if (state.merge && exists)
                        {
                            success = output.open(state.destinationVolume, state.destinationPath, O_RDONLY);
                            directory = output.isDirectory();
                            output.close();
                        }
                        if (success)
                        {
                            if (state.merge && exists &&
                                ((tree.entry.isDirectory() && !directory) ||
                                (!tree.entry.isDirectory() && (directory || !state.overwrite))))
                            {
                                // Keep conflicts in the source while allowing the rest of the job to finish.
                                state.ignoredEntry = true;
                                ++state.ignored;
                                int retained = (int)state.tree.level - (tree.entry.isDirectory() ? 0 : 1);
                                if (retained > state.retainedLevel)
                                {
                                    state.retainedLevel = retained;
                                }
                                state.tree.phase = HTTP_TREE_LEAVE;
                            } else if (tree.entry.isDirectory())
                            {
                                created = (!exists && state.destinationVolume->mkdir(state.destinationPath));
                                success = (created || (state.merge && directory));
                            } else {
                                created = output.open(state.destinationVolume, state.destinationPath,
                                    O_WRONLY | O_CREAT | (state.merge && state.overwrite ? O_TRUNC : O_EXCL));
                                success = created;
                                if (success)
                                {
                                    state.phase = FILE_COPY_DATA;
                                }
                            }
                            if (created && (state.tree.level == 0) && !state.merge)
                            {
                                state.ownsDestination = true;
                            }
                        }
                    }
                    if (!success)
                    {
                        fail(state);
                    }
                } else if (event == HTTP_TREE_EXIT)
                {
                    if (state.phase == FILE_COPY_TREE)
                    {
                        bool contentsRoot = (state.contents && (state.tree.level == 0));
                        bool retained = (tree.entry.isDirectory() &&
                            (state.retainedLevel >= (int)state.tree.level));
                        if (retained)
                        {
                            state.retainedLevel = (int)state.tree.level - 1;
                        }
                        if (!state.ignoredEntry && !contentsRoot)
                        {
                            // Delete moved entries only after their destination data has synced.
                            // NOTE: Retained directories still contain ignored source entries.
                            bool remove = (state.merge && (state.operation == FILE_MOVE) && !retained);
                            if (remove && !tree.removeEntry())
                            {
                                fail(state);
                            } else {
                                ++state.entries;
                            }
                        }
                        state.ignoredEntry = false;
                    } else if (tree.removeEntry())
                    {
                        if (state.operation == FILE_DELETE)
                        {
                            ++state.entries;
                        }
                    } else {
                        fail(state);
                    }
                } else if (event == HTTP_TREE_DONE)
                {
                    if (state.phase == FILE_REPLACE)
                    {
                        startCopy(state);
                    } else if ((state.phase == FILE_COPY_TREE) &&
                        (state.operation == FILE_MOVE) && !state.merge)
                    {
                        // Keep the entire source until all destination files have synced.
                        state.phase = FILE_DELETE_TREE;
                        if (!tree.begin(&state.tree, state.sourceVolume, state.sourcePath, -1))
                        {
                            fail(state);
                        }
                    } else {
                        close();
                        state.phase = FILE_DONE;
                    }
                } else if (event == HTTP_TREE_ERROR)
                {
                    fail(state);
                }
            }
        }
};

#endif
