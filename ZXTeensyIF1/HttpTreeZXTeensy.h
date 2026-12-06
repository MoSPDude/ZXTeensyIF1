#ifndef HTTP_TREE_ZX_TEENSY_H
#define HTTP_TREE_ZX_TEENSY_H

enum http_tree_phase_t {
    HTTP_TREE_VISIT,
    HTTP_TREE_ENTER,
    HTTP_TREE_NEXT,
    HTTP_TREE_LEAVE,
    HTTP_TREE_ASCEND,
    HTTP_TREE_FINISHED,
    HTTP_TREE_FAILED
};

enum http_tree_event_t {
    HTTP_TREE_WAIT,
    HTTP_TREE_ENTRY,
    HTTP_TREE_EXIT,
    HTTP_TREE_DONE,
    HTTP_TREE_ERROR
};

typedef struct {
    char path[MAX_PATH];
    char name[MAX_PATH];
    uint16_t rootLength;
    uint16_t level;
    int depth;
    http_tree_phase_t phase;
} http_tree_state_t;

typedef struct {
    http_tree_state_t tree;
    char destinationRoot[MAX_PATH];
    char destinationPath[MAX_PATH];
    uint64_t bytes;
    uint32_t entries;
    uint32_t ignored;
    FsVolume* sourceVolume;
    FsVolume* destinationVolume;
    const char* sourcePath;
    int depth;
    int retainedLevel;
    uint8_t operation;
    uint8_t phase;
    bool failed;
    bool aborted;
    bool ownsDestination;
    bool merge;
    bool contents;
    bool overwrite;
    bool ignoredEntry;
} http_workspace_t;

// Reconstruct each parent's cursor from the completed directory's own index,
// so traversal needs a constant number of handles at any directory depth.
class HttpTreeZXTeensy {
public:
    FsFile directory;
    FsFile entry;
    http_tree_state_t* state = 0;
    FsVolume* volume = 0;

    void close()
    {
        entry.close();
        directory.close();
    }

    bool begin(http_tree_state_t* workspace, FsVolume* filesystem,
        const char* path, int depth)
    {
        close();
        state = workspace;
        volume = filesystem;
        size_t length = strlen(path);
        bool success = (length > 0) && (length < MAX_PATH);
        if (success)
        {
            memmove(state->path, path, length + 1);
            state->rootLength = length;
            state->level = 0;
            state->depth = depth;
            success = entry.open(volume, state->path, O_RDONLY);
        }
        state->phase = success ? HTTP_TREE_VISIT : HTTP_TREE_FAILED;
        return success;
    }

    bool removeEntry()
    {
        bool removed;
        if (entry.isDirectory())
        {
            removed = entry.rmdir();
        } else {
            uint32_t index = entry.dirIndex();
            entry.close();
            bool opened = directory ? entry.open(&directory, index, O_WRONLY) :
                entry.open(volume, state->path, O_WRONLY);
            removed = opened && entry.remove();
        }
        return removed;
    }

    http_tree_event_t step()
    {
        http_tree_event_t event = HTTP_TREE_WAIT;
        switch (state->phase)
        {
            case HTTP_TREE_VISIT :
                state->phase = HTTP_TREE_ENTER;
                event = HTTP_TREE_ENTRY;
                break;
            case HTTP_TREE_ENTER :
                if (entry.isDirectory() && ((state->depth < 0) ||
                    (state->level < state->depth)))
                {
                    directory.close();
                    directory = entry;
                    entry.close();
                    state->phase = HTTP_TREE_NEXT;
                } else {
                    state->phase = HTTP_TREE_LEAVE;
                }
                break;
            case HTTP_TREE_NEXT :
                if (entry.openNext(&directory, O_RDONLY))
                {
                    size_t length = strlen(state->path);
                    bool separator = state->path[length - 1] != '/';
                    bool named = entry.getName(state->name, MAX_PATH) > 0;
                    size_t nameLength = named ? strlen(state->name) : 0;
                    if (named && (length + separator + nameLength < MAX_PATH))
                    {
                        if (separator)
                        {
                            state->path[length++] = '/';
                        }
                        memcpy(state->path + length, state->name, nameLength + 1);
                        ++state->level;
                        state->phase = HTTP_TREE_VISIT;
                    } else {
                        state->phase = HTTP_TREE_FAILED;
                    }
                } else if (directory.getError())
                {
                    state->phase = HTTP_TREE_FAILED;
                } else {
                    entry = directory;
                    directory.close();
                    state->phase = HTTP_TREE_LEAVE;
                }
                break;
            case HTTP_TREE_LEAVE :
                if ((state->level > 0) && !directory)
                {
                    uint32_t index = entry.dirIndex();
                    entry.close();
                    char* separator = strrchr(state->path, '/');
                    char* end = separator == state->path ? separator + 1 : separator;
                    char saved = *end;
                    *end = 0;
                    bool opened = directory.open(volume, state->path, O_RDONLY);
                    *end = saved;
                    // Position the parent before EXIT can delete this entry.
                    if (!opened || !entry.open(&directory, index, O_RDONLY))
                    {
                        state->phase = HTTP_TREE_FAILED;
                    }
                }
                if (state->phase != HTTP_TREE_FAILED)
                {
                    state->phase = HTTP_TREE_ASCEND;
                    event = HTTP_TREE_EXIT;
                }
                break;
            case HTTP_TREE_ASCEND :
                entry.close();
                if (state->level > 0)
                {
                    char* separator = strrchr(state->path, '/');
                    separator[separator == state->path ? 1 : 0] = 0;
                    --state->level;
                    state->phase = HTTP_TREE_NEXT;
                } else {
                    close();
                    state->phase = HTTP_TREE_FINISHED;
                }
                break;
            case HTTP_TREE_FINISHED :
                event = HTTP_TREE_DONE;
                break;
            case HTTP_TREE_FAILED :
                close();
                event = HTTP_TREE_ERROR;
                break;
        }
        return event;
    }
};

#endif
