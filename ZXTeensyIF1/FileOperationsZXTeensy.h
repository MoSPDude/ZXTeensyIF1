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
        void fail(http_workspace_t& state, bool destinationPresent = true)
        {
            close();
            bool rollback = (((state.phase == FILE_COPY_TREE) ||
                (state.phase == FILE_COPY_DATA)) && state.ownsDestination &&
                destinationPresent);
            state.failed = true;
            state.phase = FILE_DONE;
            if (rollback && tree.begin(&state.tree, state.destinationVolume,
                state.destinationRoot, -1))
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
                (state.sourceVolume == state.destinationVolume))
            {
                state.failed = !state.sourceVolume->rename(state.sourcePath,
                    state.destinationRoot);
                state.phase = FILE_DONE;
            } else if (!tree.begin(&state.tree, state.sourceVolume,
                state.sourcePath, state.depth))
            {
                fail(state);
            }
        }

        void begin(http_workspace_t& state, FsVolume* source, const char* path,
            FsVolume* destination, file_operation_t operation, int depth = -1,
            bool replace = false)
        {
            close();
            state.sourceVolume = source;
            state.destinationVolume = destination;
            state.sourcePath = path;
            state.operation = operation;
            state.depth = depth;
            state.bytes = 0;
            state.entries = 0;
            state.failed = false;
            state.aborted = false;
            state.ownsDestination = false;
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
                    int length = snprintf(state.destinationPath, MAX_PATH, "%s%s",
                        state.destinationRoot, state.tree.path + state.tree.rootLength);
                    bool created = false;
                    if ((length > 0) && (length < MAX_PATH))
                    {
                        if (tree.entry.isDirectory())
                        {
                            created = (!state.destinationVolume->exists(state.destinationPath) &&
                                state.destinationVolume->mkdir(state.destinationPath));
                        } else {
                            created = output.open(state.destinationVolume, state.destinationPath,
                                O_WRONLY | O_CREAT | O_EXCL);
                            if (created)
                            {
                                state.phase = FILE_COPY_DATA;
                            }
                        }
                    }
                    if (created && (state.tree.level == 0))
                    {
                        state.ownsDestination = true;
                    }
                    if (!created)
                    {
                        fail(state);
                    }
                } else if (event == HTTP_TREE_EXIT)
                {
                    if (state.phase == FILE_COPY_TREE)
                    {
                        ++state.entries;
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
                        (state.operation == FILE_MOVE))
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
