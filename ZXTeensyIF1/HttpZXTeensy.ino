
#include "HttpZXTeensy.h"
#include "UartZXTeensy.h"

typedef enum {
    HTTP_ACTION_UNKNOWN,
    HTTP_ACTION_OPTIONS,
    HTTP_ACTION_GET,
    HTTP_ACTION_HEAD,
    HTTP_ACTION_PUT,
    HTTP_ACTION_LOCK,
    HTTP_ACTION_UNLOCK,
    HTTP_ACTION_PROPFIND,
    HTTP_ACTION_PROPPATCH,
    HTTP_ACTION_MKCOL,
    HTTP_ACTION_MOVE,
    HTTP_ACTION_COPY,
    HTTP_ACTION_DELETE,
    HTTP_ACTION_NOT_IMPLEMENTED
} http_action_t;

enum http_dav_property_t {
    HTTP_DAV_DISPLAYNAME       = 1 << 0,
    HTTP_DAV_RESOURCETYPE      = 1 << 1,
    HTTP_DAV_CONTENTLENGTH     = 1 << 2,
    HTTP_DAV_CONTENTTYPE       = 1 << 3,
    HTTP_DAV_LASTMODIFIED      = 1 << 4,
    HTTP_DAV_CREATIONDATE      = 1 << 5,
    HTTP_DAV_ETAG              = 1 << 6
};

static const uint16_t HTTP_DAV_ALL_PROPERTIES =
    HTTP_DAV_DISPLAYNAME | HTTP_DAV_RESOURCETYPE |
    HTTP_DAV_CONTENTLENGTH | HTTP_DAV_CONTENTTYPE |
    HTTP_DAV_LASTMODIFIED | HTTP_DAV_CREATIONDATE | HTTP_DAV_ETAG;

void httpUpdateServerStatus(http_action_t action, size_t bytes);
void httpQueueData(const uint8_t* data, size_t size, bool countGet = false);

// Occasionally, receive 2 x MTU into buffer, so size over (2 * 1500)
static const size_t PACKET_BUFFER_SIZE = (RAM_PAGE_SIZE / 2);
static const size_t CONTENT_BUFFER_SIZE = (EXT_RAM_PAGE_COUNT - 1) * RAM_PAGE_SIZE;
static const size_t MAX_TX_PACKET_SIZE = 1500;
static const size_t MAX_RX_PACKET_SIZE = 2048;
static const uint32_t HTTP_REQUEST_TIMEOUT_MS = 30000;
static const uint32_t HTTP_CLOSE_GRACE_MS = 500;
static const uint32_t HTTP_REDRAW_INTERVAL_MS = 500;
static const size_t HTTP_COPY_BLOCK_SIZE = 4096;

enum http_job_phase_t {
    HTTP_JOB_IDLE,
    HTTP_JOB_WALK,
    HTTP_JOB_COPY_FILE,
    HTTP_JOB_DOWNLOAD,
    HTTP_JOB_HTML_BODY,
    HTTP_JOB_DAV_ROOT,
    HTTP_JOB_DAV_END,
    HTTP_JOB_RESULT,
    HTTP_JOB_FINISH
};

enum http_walk_action_t {
    HTTP_WALK_COPY,
    HTTP_WALK_DELETE,
    HTTP_WALK_REPLACE,
    HTTP_WALK_ROLLBACK,
    HTTP_WALK_DAV,
    HTTP_WALK_HTML
};

enum http_tx_phase_t {
    HTTP_TX_IDLE,
    HTTP_TX_COMMAND,
    HTTP_TX_PROMPT,
    HTTP_TX_WRITE,
    HTTP_TX_ACK
};

// ESP-01S supports a maximum of 5 connections
static const uint8_t HTTP_MAX_CONNECTIONS = 5;

typedef struct {
    bool connected;
    bool closing;
    uint32_t generation;
    size_t pendingBytes;
    uint32_t pendingGeneration;
    uint32_t lastProgress;
    uint32_t closeStarted;
} http_connection_t;

uint8_t* const httpPacketBuffer = (uint8_t*)divMmcExtRamArray[0];
char* const httpHeaderBuffer = (char*)&(divMmcExtRamArray[0][PACKET_BUFFER_SIZE]);
uint8_t* const httpContentBuffer = (uint8_t*)divMmcExtRamArray[1];
uint8_t httpDiscardBuffer[64];
volatile bool httpEnabled = false;
http_connection_t httpConnections[HTTP_MAX_CONNECTIONS];
int8_t httpActiveConnection = -1;
uint32_t httpActiveGeneration = 0;
uint8_t httpNextConnection = 0;
bool httpRequestFinished = false;
bool httpConnectionClosed = false;
size_t httpPacketBufferIndex = 0;
char httpAtLine[64];
size_t httpAtLineIndex = 0;
DMAMEM char httpServerStatus[(MENU_STR_LEN + 1)];
http_action_t httpAction = HTTP_ACTION_UNKNOWN;
char httpURLPath[MAX_PATH];

File httpUploadFile;
size_t httpUploadBytesWritten = 0;
size_t httpUploadContentLength = 0;
bool httpUploadCreated = false;
size_t httpResponseLength = 0;
bool httpResponseOverflow = false;
size_t httpPutBytesTransferred = 0;
size_t httpGetBytesTransferred = 0;
uint32_t httpLockTokenCounter = 0;

// Keep the persistent filesystem handles out of the RAM1 stack budget.
DMAMEM HttpTreeZXTeensy httpTree;
DMAMEM FsFile httpCopyFile;
http_job_phase_t httpJobPhase = HTTP_JOB_IDLE;
http_walk_action_t httpWalkAction = HTTP_WALK_COPY;
http_action_t httpJobAction = HTTP_ACTION_UNKNOWN;
bool httpJobFailed = false;
bool httpJobAborted = false;
bool httpJobCreated = false;
bool httpJobSendBody = true;
bool httpJobPropertyNames = false;
bool httpJobStreamed = false;
int httpJobDepth = -1;
uint16_t httpJobProperties = 0;
bool httpProgressDirty = false;
uint32_t httpLastRedraw = 0;
DMAMEM char httpOperationStatus[(MENU_STR_LEN + 1)];
DMAMEM char httpOperationPath[MAX_PATH];

http_tx_phase_t httpTxPhase = HTTP_TX_IDLE;
const uint8_t* httpTxData = 0;
size_t httpTxRemaining = 0;
size_t httpTxPacketSize = 0;
size_t httpTxWritten = 0;
uint32_t httpTxProgress = 0;
bool httpTxAcknowledged = false;
bool httpTxFailed = false;
bool httpTxCountGet = false;

void httpUpdateServerStatus(http_action_t action, size_t bytes)
{
    if (action == HTTP_ACTION_PUT)
    {
        httpPutBytesTransferred += bytes;
    } else if (action == HTTP_ACTION_GET)
    {
        httpGetBytesTransferred += bytes;
    }
    char put[MENU_KILOBYTE_TEXT_SIZE];
    char get[MENU_KILOBYTE_TEXT_SIZE];
    menuFormatKilobytes(put, sizeof(put), httpPutBytesTransferred);
    menuFormatKilobytes(get, sizeof(get), httpGetBytesTransferred);
    if (snprintf(httpServerStatus, (MENU_STR_LEN + 1), " > PUT %s GET %s",
        put, get) >= (MENU_STR_LEN + 1))
    {
        httpServerStatus[MENU_STR_LEN] = 0;
    }
    httpProgressDirty = true;
}

const char* httpFindHeaderValue(char* header, const char* name)
{
    size_t nameLength = strlen(name);
    char* candidate = header;
    while ((candidate = strchr(candidate, '\n')) != 0)
    {
        if (strlen(candidate) >= nameLength)
        {
            char saved = candidate[nameLength];
            candidate[nameLength] = 0;
            bool match = (stricmp(candidate, name) == 0);
            candidate[nameLength] = saved;
            if (match)
            {
                const char* value = candidate + nameLength;
                while ((*value == ' ') || (*value == '\t'))
                {
                    ++value;
                }
                return value;
            }
        }
        ++candidate;
    }
    return 0;
}

bool httpBodyContains(const uint8_t* content, size_t size, const char* token)
{
    size_t tokenLength = strlen(token);
    if ((tokenLength > 0) && (tokenLength <= size))
    {
        for (size_t i = 0; i <= (size - tokenLength); ++i)
        {
            size_t j = 0;
            while ((j < tokenLength) && (content[i + j] == token[j]))
            {
                ++j;
            }
            if (j == tokenLength)
            {
                return true;
            }
        }
    }
    return false;
}

void httpResetConnection(uint8_t connectionId)
{
    if (connectionId < HTTP_MAX_CONNECTIONS)
    {
        // Preserve the generation to distinguish sockets sharing an ESP ID.
        httpConnections[connectionId].connected = false;
        httpConnections[connectionId].closing = false;
        httpConnections[connectionId].pendingBytes = 0;
        httpConnections[connectionId].pendingGeneration = 0;
        httpConnections[connectionId].lastProgress = 0;
        httpConnections[connectionId].closeStarted = 0;
    }
}

void httpHandleAtLine(char* line)
{
    if (httpTxPhase != HTTP_TX_IDLE)
    {
        const char* response = line;
        while ((*response == ' ') || (*response == '\t'))
        {
            ++response;
        }
        if (strcmp(response, "SEND OK") == 0)
        {
            httpTxAcknowledged = true;
        } else if ((strcmp(response, "ERROR") == 0) ||
            (strcmp(response, "SEND FAIL") == 0))
        {
            httpTxFailed = true;
        }
    }
    int connectionId;
    unsigned long length;
    if (sscanf(line, "+IPD,%d,%lu", &connectionId, &length) == 2)
    {
        if ((connectionId >= 0) &&
            (connectionId < HTTP_MAX_CONNECTIONS))
        {
            // In passive receive mode this is the total number of bytes
            // currently buffered for the connection, not a delta.
            httpConnections[connectionId].connected = true;
            httpConnections[connectionId].pendingBytes = length;
            ++httpConnections[connectionId].pendingGeneration;
            httpConnections[connectionId].lastProgress = millis();
        }
    } else {
        char status[16];
        if ((sscanf(line, "%d,%15s", &connectionId, status) == 2) &&
            (connectionId >= 0) &&
            (connectionId < HTTP_MAX_CONNECTIONS))
        {
            if (strcmp(status, "CONNECT") == 0)
            {
                // Keep cleanup for the previous socket away from a reused ID.
                if (httpActiveConnection == connectionId)
                {
                    httpConnectionClosed = true;
                }
                httpResetConnection(connectionId);
                ++httpConnections[connectionId].generation;
                httpConnections[connectionId].connected = true;
                httpConnections[connectionId].lastProgress = millis();
            } else if (strcmp(status, "CLOSED") == 0)
            {
                httpResetConnection(connectionId);
                if (httpActiveConnection == connectionId)
                {
                    httpConnectionClosed = true;
                }
            }
        }
    }
}

void httpConsumeAtByte(uint8_t value)
{
    if (value == '\n')
    {
        httpAtLine[httpAtLineIndex] = 0;
        httpHandleAtLine(httpAtLine);
        httpAtLineIndex = 0;
    } else if (value != '\r')
    {
        if (httpAtLineIndex < (sizeof(httpAtLine) - 1))
        {
            httpAtLine[httpAtLineIndex++] = value;
        } else {
            httpAtLineIndex = 0;
        }
    }
}

bool httpWaitFor(const char *token, uint32_t timeout = 3000)
{
    bool found = false;
    size_t index = 0;
    uint32_t start = millis();
    while (!found && ((millis() - start) < timeout))
    {
        while (!found && Serial8.available())
        {
            uint8_t value = Serial8.read();
            httpConsumeAtByte(value);
            if (value != (uint8_t)token[index])
            {
                index = (value == (uint8_t)token[0]) ? 1 : 0;
            } else {
                ++index;
            }
            if (token[index] == 0)
            {
                // A prompt has no line ending. Do not let it prefix the next
                // unsolicited status line.
                if ((token[0] == '>') && (token[1] == 0))
                {
                    httpAtLineIndex = 0;
                }
                found = true;
            }
        }
#ifdef HDMI_CDC_OUTPUT
        if (!found)
        {
            hdmiSubLoop();
        }
#endif
    }
    return found;
}

void httpDrainAtInput()
{
    size_t count = 0;
    while (Serial8.available() && (count++ < 256))
    {
        uint8_t value = Serial8.read();
        if ((httpTxPhase == HTTP_TX_PROMPT) && (value == '>'))
        {
            httpTxPhase = HTTP_TX_WRITE;
            httpTxProgress = millis();
            httpAtLineIndex = 0;
        } else {
            httpConsumeAtByte(value);
        }
    }
}

size_t httpSendData(const uint8_t *data, size_t size)
{
    size_t totalBytesSent = 0;
    while (size > 0)
    {
        size_t bytesSent = ((size >= MAX_TX_PACKET_SIZE) ?
            MAX_TX_PACKET_SIZE : size);
        Serial8.print(HTTP_STRINGS[HTTP_STR_AT_SEND]);
        Serial8.print(httpActiveConnection);
        Serial8.print(",");
        Serial8.println(bytesSent);
        if (httpWaitFor(">"))
        {
            // Keep HDMI running while the UART transmits the response.
            size_t written = 0;
            while (written < bytesSent)
            {
                size_t count = Serial8.availableForWrite();
                if (count > (bytesSent - written))
                {
                    count = bytesSent - written;
                }
                if (count > 0)
                {
                    written += Serial8.write(data + written, count);
                }
#ifdef HDMI_CDC_OUTPUT
                hdmiSubLoop();
#endif
            }
            if (!httpWaitFor(HTTP_STRINGS[HTTP_STR_AT_SEND_OK]))
            {
                break;
            }
            data += bytesSent;
            size -= bytesSent;
            totalBytesSent += bytesSent;
        } else {
            break;
        }
    }
    return totalBytesSent;
}

void httpSendText(const char* text)
{
    httpSendData((const uint8_t*)text, strlen(text));
}

void httpResponseBegin()
{
    httpResponseLength = 0;
    httpResponseOverflow = false;
}

void httpResponseAppend(const char* text, size_t length)
{
    if (httpResponseOverflow ||
        (length > (CONTENT_BUFFER_SIZE - httpResponseLength)))
    {
        httpResponseOverflow = true;
        return;
    }
    memcpy(httpContentBuffer + httpResponseLength, text, length);
    httpResponseLength += length;
}

void httpResponseAppend(const char* text)
{
    httpResponseAppend(text, strlen(text));
}

void httpResponseAppend(char value)
{
    httpResponseAppend(&value, 1);
}

void httpResponseAppendNumber(unsigned long long value,
    bool hexadecimal = false)
{
    char text[24];
    char* end = text + sizeof(text);
    char* begin = end;
    unsigned int base = hexadecimal ? 16 : 10;
    const char* digits = HTTP_STRINGS[HTTP_STR_HEX];
    do
    {
        *--begin = digits[value % base];
        value /= base;
    } while (value != 0);
    httpResponseAppend(begin, end - begin);
}

bool httpSendResponse()
{
    if (httpResponseOverflow)
    {
        return false;
    }
    return httpSendData(httpContentBuffer, httpResponseLength) == httpResponseLength;
}

void httpSendHeader(const char *code, const char *type, size_t length)
{
    int size = snprintf(httpHeaderBuffer, PACKET_BUFFER_SIZE,
        "%s%s\r\n%s%d\r\n%s%s\r\n%s",
        HTTP_STRINGS[HTTP_STR_HTTP_PREFIX], code,
        HTTP_STRINGS[HTTP_STR_CONTENT_LENGTH], length,
        HTTP_STRINGS[HTTP_STR_CONTENT_TYPE], type,
        HTTP_STRINGS[HTTP_STR_CONNECTION_CLOSE]);
    if ((size > 0) && (size < (int)PACKET_BUFFER_SIZE))
    {
        httpSendData((const uint8_t*)httpHeaderBuffer, size);
    }
}

void httpSend404()
{
    httpSendHeader(HTTP_STRINGS[HTTP_STR_HTTP_404],
        HTTP_STRINGS[HTTP_STR_TEXT_PLAIN], 0);
}

void httpSendNotImplemented()
{
    httpSendHeader(HTTP_STRINGS[HTTP_STR_HTTP_501],
        HTTP_STRINGS[HTTP_STR_TEXT_PLAIN], 0);
}

void httpFinishConnection()
{
    httpAction = HTTP_ACTION_UNKNOWN;
    httpRequestFinished = true;
}

void httpCloseConnection()
{
    if ((httpActiveConnection >= 0) && !httpConnectionClosed &&
        (httpConnections[httpActiveConnection].generation == httpActiveGeneration))
    {
        Serial8.print(HTTP_STRINGS[HTTP_STR_AT_CLOSE]);
        Serial8.println(httpActiveConnection);
        httpWaitFor(HTTP_STRINGS[HTTP_STR_AT_OK]);
        httpConnectionClosed = true;
    }
}

void urldecode2(char *dst, const char *src)
{
    char a, b;
    while (*src)
    {
        if ((*src == '%') &&
            ((a = src[1]) && (b = src[2])) &&
            (isxdigit(a) && isxdigit(b)))
        {
            if (a >= 'a')
                a -= 'a'-'A';
            if (a >= 'A')
                a -= ('A' - 10);
            else
                a -= '0';
            if (b >= 'a')
                b -= 'a'-'A';
            if (b >= 'A')
                b -= ('A' - 10);
            else
                b -= '0';
            *dst++ = (16 * a) + b;
            src += 3;
        } else if (*src == '+')
        {
            *dst++ = ' ';
            src++;
        } else {
            *dst++ = *src++;
        }
    }
    *dst++ = '\0';
}

size_t httpGetUrlPath(char* destination, const char* source)
{
    urldecode2(destination, source);

    // Trim trailing '/' characters
    size_t pathLength = strlen(destination);
    while ((pathLength > 1) && (destination[pathLength - 1] == '/'))
    {
        destination[--pathLength] = 0;
    }
    return pathLength;
}

void httpPerformOptions()
{
    int size = snprintf(httpHeaderBuffer, PACKET_BUFFER_SIZE,
        "%s%s\r\n%s%s%s%s%s",
        HTTP_STRINGS[HTTP_STR_HTTP_PREFIX], HTTP_STRINGS[HTTP_STR_HTTP_200],
        HTTP_STRINGS[HTTP_STR_ALLOW], HTTP_STRINGS[HTTP_STR_DAV],
        HTTP_STRINGS[HTTP_STR_CONTENT_LENGTH],
        HTTP_STRINGS[HTTP_STR_CONTENT_LENGTH_ZERO],
        HTTP_STRINGS[HTTP_STR_CONNECTION_CLOSE]);
    if ((size > 0) && (size < (int)PACKET_BUFFER_SIZE))
    {
        httpSendData((const uint8_t*)httpHeaderBuffer, size);
    }

    // Close
    httpFinishConnection();
}

void httpPerformGet(bool sendBody)
{
    httpBeginJob();
    httpJobSendBody = sendBody;
    if (httpTree.begin(&httpWorkspace.tree, &SD.sdfs, httpURLPath, 1))
    {
        if (httpTree.entry.isDirectory())
        {
            httpWalkAction = HTTP_WALK_HTML;
            httpResponseBegin();
            httpResponseAppend(HTTP_STRINGS[HTTP_STR_HTML_BEGIN]);
        } else {
            httpWorkspace.entries = 1;
            httpQueueHeader(HTTP_STRINGS[HTTP_STR_HTTP_200],
                HTTP_STRINGS[HTTP_STR_BINARY_TYPE], httpTree.entry.size());
            httpJobStreamed = true;
            httpJobPhase = sendBody ? HTTP_JOB_DOWNLOAD : HTTP_JOB_FINISH;
        }
    } else {
        httpJobPhase = HTTP_JOB_IDLE;
        httpJobAction = HTTP_ACTION_UNKNOWN;
        httpSend404();
        httpFinishConnection();
    }
}

void httpAppendXmlEscaped(const char* text)
{
    while (*text != 0)
    {
        switch (*text)
        {
            case '&': httpResponseAppend(HTTP_STRINGS[HTTP_STR_XML_AMP]); break;
            case '<': httpResponseAppend(HTTP_STRINGS[HTTP_STR_XML_LT]); break;
            case '>': httpResponseAppend(HTTP_STRINGS[HTTP_STR_XML_GT]); break;
            case '\"': httpResponseAppend(HTTP_STRINGS[HTTP_STR_XML_QUOT]); break;
            case '\'': httpResponseAppend(HTTP_STRINGS[HTTP_STR_XML_APOS]); break;
            default: httpResponseAppend(*text); break;
        }
        ++text;
    }
}

void httpAppendEncodedHref(const char* path, bool directory)
{
    const char* hex = HTTP_STRINGS[HTTP_STR_HEX];
    const uint8_t* ptr = (const uint8_t*)path;
    if (*ptr != '/')
    {
        httpResponseAppend('/');
    }
    while (*ptr != 0)
    {
        uint8_t c = *ptr++;
        if (isalnum(c) || (c == '/') || (c == '-') || (c == '_') ||
            (c == '.') || (c == '~'))
        {
            httpResponseAppend((char)c);
        } else {
            httpResponseAppend('%');
            httpResponseAppend(hex[c >> 4]);
            httpResponseAppend(hex[c & 0x0F]);
        }
    }
    if (directory && (httpResponseLength > 0) &&
        (httpContentBuffer[httpResponseLength - 1] != '/'))
    {
        httpResponseAppend('/');
    }
}

int httpDavFullYear(int year)
{
    return (year < 1900) ? year + 1900 : year;
}

int httpDavWeekday(int year, int month, int day)
{
    static const int offsets[] = { 0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4 };
    if (month < 3)
    {
        --year;
    }
    return (year + year / 4 - year / 100 + year / 400 +
        offsets[month - 1] + day) % 7;
}

void httpDavAppendHttpDate(const DateTimeFields& date)
{
    char text[40];
    int year = httpDavFullYear(date.year);
    int month = date.mon + 1;
    if ((month < 1) || (month > 12))
    {
        month = 1;
    }
    snprintf(text, sizeof(text), HTTP_STRINGS[HTTP_STR_DATE_HTTP_FORMAT],
        HTTP_STRINGS[HTTP_STR_SUN + httpDavWeekday(year, month, date.mday)],
        date.mday, HTTP_STRINGS[HTTP_STR_JAN + month - 1], year,
        date.hour, date.min, date.sec);
    httpResponseAppend(text);
}

void httpDavAppendIsoDate(const DateTimeFields& date)
{
    char text[32];
    int month = date.mon + 1;
    if ((month < 1) || (month > 12))
    {
        month = 1;
    }
    snprintf(text, sizeof(text), HTTP_STRINGS[HTTP_STR_DATE_ISO_FORMAT],
        httpDavFullYear(date.year), month, date.mday,
        date.hour, date.min, date.sec);
    httpResponseAppend(text);
}

uint16_t httpDavRequestedProperties(const uint8_t* content, size_t size)
{
    if ((size == 0) || httpBodyContains(content, size,
        HTTP_STRINGS[HTTP_STR_ALLPROP]))
    {
        return HTTP_DAV_ALL_PROPERTIES;
    }

    uint16_t properties = 0;
    if (httpBodyContains(content, size, HTTP_STRINGS[HTTP_STR_DISPLAYNAME]))
        properties |= HTTP_DAV_DISPLAYNAME;
    if (httpBodyContains(content, size, HTTP_STRINGS[HTTP_STR_RESOURCETYPE]))
        properties |= HTTP_DAV_RESOURCETYPE;
    if (httpBodyContains(content, size, HTTP_STRINGS[HTTP_STR_CONTENTLENGTH_PROP]))
        properties |= HTTP_DAV_CONTENTLENGTH;
    if (httpBodyContains(content, size, HTTP_STRINGS[HTTP_STR_CONTENTTYPE_PROP]))
        properties |= HTTP_DAV_CONTENTTYPE;
    if (httpBodyContains(content, size, HTTP_STRINGS[HTTP_STR_LASTMODIFIED]))
        properties |= HTTP_DAV_LASTMODIFIED;
    if (httpBodyContains(content, size, HTTP_STRINGS[HTTP_STR_CREATIONDATE]))
        properties |= HTTP_DAV_CREATIONDATE;
    if (httpBodyContains(content, size, HTTP_STRINGS[HTTP_STR_ETAG]))
        properties |= HTTP_DAV_ETAG;
    return properties;
}

void httpDavAppendEmptyProperty(uint16_t properties,
    uint16_t property, const char* name)
{
    if ((properties & property) != 0)
    {
        httpResponseAppend(HTTP_STRINGS[HTTP_STR_XML_TAG_BEGIN]);
        httpResponseAppend(name);
        httpResponseAppend(HTTP_STRINGS[HTTP_STR_XML_EMPTY_END]);
    }
}

bool httpDavGetFileTime(FsFile& file, DateTimeFields& date, bool created)
{
    uint16_t day, time;
    bool present = created ? file.getCreateDateTime(&day, &time) :
        file.getModifyDateTime(&day, &time);
    if (present && ((day != 0) || (time != 0)))
    {
        date.sec = FS_SECOND(time);
        date.min = FS_MINUTE(time);
        date.hour = FS_HOUR(time);
        date.mday = FS_DAY(day);
        date.mon = FS_MONTH(day) - 1;
        date.year = FS_YEAR(day) - 1900;
    } else {
        present = false;
    }
    return present;
}

void httpDavAppendResponse(FsFile& file, const char* filePath,
    uint16_t properties, bool propertyNames)
{
    bool directory = file.isDirectory();
    httpResponseAppend(HTTP_STRINGS[HTTP_STR_XML_RESPONSE_BEGIN]);
    httpAppendEncodedHref(filePath, directory);
    httpResponseAppend(HTTP_STRINGS[HTTP_STR_XML_HREF_END]);

    if (propertyNames)
    {
        httpDavAppendEmptyProperty(properties, HTTP_DAV_DISPLAYNAME,
            HTTP_STRINGS[HTTP_STR_DISPLAYNAME]);
        httpDavAppendEmptyProperty(properties, HTTP_DAV_RESOURCETYPE,
            HTTP_STRINGS[HTTP_STR_RESOURCETYPE]);
        httpDavAppendEmptyProperty(properties, HTTP_DAV_CONTENTLENGTH,
            HTTP_STRINGS[HTTP_STR_CONTENTLENGTH_PROP]);
        httpDavAppendEmptyProperty(properties, HTTP_DAV_CONTENTTYPE,
            HTTP_STRINGS[HTTP_STR_CONTENTTYPE_PROP]);
        httpDavAppendEmptyProperty(properties, HTTP_DAV_LASTMODIFIED,
            HTTP_STRINGS[HTTP_STR_LASTMODIFIED]);
        httpDavAppendEmptyProperty(properties, HTTP_DAV_CREATIONDATE,
            HTTP_STRINGS[HTTP_STR_CREATIONDATE]);
        httpDavAppendEmptyProperty(properties, HTTP_DAV_ETAG,
            HTTP_STRINGS[HTTP_STR_ETAG]);
    } else {
        if ((properties & HTTP_DAV_DISPLAYNAME) != 0)
        {
            httpResponseAppend(HTTP_STRINGS[HTTP_STR_XML_DISPLAY_BEGIN]);
            httpAppendXmlEscaped(
                (strcmp(filePath, "/") == 0) ?
                "/" : strrchr(filePath, '/') + 1);
            httpResponseAppend(HTTP_STRINGS[HTTP_STR_XML_DISPLAY_END]);
        }
        if ((properties & HTTP_DAV_RESOURCETYPE) != 0)
        {
            httpResponseAppend(directory ?
                HTTP_STRINGS[HTTP_STR_XML_RESOURCE_DIR] :
                HTTP_STRINGS[HTTP_STR_XML_RESOURCE_FILE]);
        }
        if ((properties & HTTP_DAV_CONTENTLENGTH) != 0)
        {
            httpResponseAppend(HTTP_STRINGS[HTTP_STR_XML_LENGTH_BEGIN]);
            httpResponseAppendNumber(directory ? 0 : file.size());
            httpResponseAppend(HTTP_STRINGS[HTTP_STR_XML_LENGTH_END]);
        }
        if ((properties & HTTP_DAV_CONTENTTYPE) != 0)
        {
            httpResponseAppend(HTTP_STRINGS[HTTP_STR_XML_TYPE_BEGIN]);
            httpResponseAppend(directory ?
                HTTP_STRINGS[HTTP_STR_DIRECTORY_TYPE] :
                HTTP_STRINGS[HTTP_STR_BINARY_TYPE]);
            httpResponseAppend(HTTP_STRINGS[HTTP_STR_XML_TYPE_END]);
        }

        DateTimeFields modified;
        bool hasModified = httpDavGetFileTime(file, modified, false);
        if (((properties & HTTP_DAV_LASTMODIFIED) != 0) && hasModified)
        {
            httpResponseAppend(HTTP_STRINGS[HTTP_STR_XML_MODIFIED_BEGIN]);
            httpDavAppendHttpDate(modified);
            httpResponseAppend(HTTP_STRINGS[HTTP_STR_XML_MODIFIED_END]);
        }
        DateTimeFields created;
        if (((properties & HTTP_DAV_CREATIONDATE) != 0) && httpDavGetFileTime(file, created, true))
        {
            httpResponseAppend(HTTP_STRINGS[HTTP_STR_XML_CREATED_BEGIN]);
            httpDavAppendIsoDate(created);
            httpResponseAppend(HTTP_STRINGS[HTTP_STR_XML_CREATED_END]);
        }
        if ((properties & HTTP_DAV_ETAG) != 0)
        {
            httpResponseAppend(HTTP_STRINGS[HTTP_STR_XML_ETAG_BEGIN]);
            httpResponseAppendNumber(file.size(), true);
            if (hasModified)
            {
                httpResponseAppend('-');
                httpResponseAppendNumber(httpDavFullYear(modified.year), true);
                httpResponseAppendNumber(modified.mon + 1, true);
                httpResponseAppendNumber(modified.mday, true);
                httpResponseAppendNumber(modified.hour, true);
                httpResponseAppendNumber(modified.min, true);
                httpResponseAppendNumber(modified.sec, true);
            }
            httpResponseAppend(HTTP_STRINGS[HTTP_STR_XML_ETAG_END]);
        }
    }

    httpResponseAppend(HTTP_STRINGS[HTTP_STR_XML_PROP_OK]);
    httpResponseAppend(HTTP_STRINGS[HTTP_STR_XML_PROP_END]);
}

void httpPerformPropfind(uint8_t* content, size_t size)
{
    const char* depthValue = httpFindHeaderValue(httpHeaderBuffer,
        HTTP_STRINGS[HTTP_STR_DEPTH]);
    int depth = -1;
    bool validDepth = true;
    if (depthValue != 0)
    {
        if (*depthValue == '0')
        {
            depth = 0;
        } else if (*depthValue == '1')
        {
            depth = 1;
        } else {
            validDepth = tolower((unsigned char)*depthValue) == 'i';
        }
    }
    if (httpUploadBytesWritten >= CONTENT_BUFFER_SIZE)
    {
        httpSendHeader(HTTP_STRINGS[HTTP_STR_HTTP_413],
            HTTP_STRINGS[HTTP_STR_TEXT_PLAIN], 0);
        httpFinishConnection();
    } else if (!validDepth)
    {
        httpSendHeader(HTTP_STRINGS[HTTP_STR_HTTP_400],
            HTTP_STRINGS[HTTP_STR_TEXT_PLAIN], 0);
        httpFinishConnection();
    } else {
        httpJobPropertyNames = (size > 0) &&
            httpBodyContains(content, size, HTTP_STRINGS[HTTP_STR_PROPNAME]);
        httpJobProperties = httpJobPropertyNames ? HTTP_DAV_ALL_PROPERTIES :
            httpDavRequestedProperties(content, size);
        httpBeginJob();
        httpWalkAction = HTTP_WALK_DAV;
        if (httpTree.begin(&httpWorkspace.tree, &SD.sdfs, httpURLPath, depth))
        {
            // Stream entries independently so the menu can run between sends.
            int length = snprintf(httpHeaderBuffer, PACKET_BUFFER_SIZE,
                "%s%s%s%s", HTTP_STRINGS[HTTP_STR_HTTP_207],
                HTTP_STRINGS[HTTP_STR_CONTENT_TYPE],
                HTTP_STRINGS[HTTP_STR_XML_CONTENT_TYPE],
                HTTP_STRINGS[HTTP_STR_CONNECTION_CLOSE]);
            httpQueueData((const uint8_t*)httpHeaderBuffer, length);
            httpJobStreamed = true;
            httpJobPhase = HTTP_JOB_DAV_ROOT;
        } else {
            httpJobPhase = HTTP_JOB_IDLE;
            httpJobAction = HTTP_ACTION_UNKNOWN;
            httpSend404();
            httpFinishConnection();
        }
    }
}

void httpPerformProppatch(uint8_t* content, size_t size)
{
    if (httpUploadBytesWritten >= CONTENT_BUFFER_SIZE)
    {
        httpSendHeader(HTTP_STRINGS[HTTP_STR_HTTP_413],
            HTTP_STRINGS[HTTP_STR_TEXT_PLAIN], 0);
    } else {
        File file = SD.open(httpURLPath, FILE_READ);
        if (file)
        {
            bool directory = file.isDirectory();
            file.close();
            if ((httpUploadBytesWritten == 0) ||
                (!httpBodyContains(content, size, HTTP_STRINGS[HTTP_STR_PROPERTYUPDATE])) ||
                ((!httpBodyContains(content, size, HTTP_STRINGS[HTTP_STR_SET_TAG])) &&
                 (!httpBodyContains(content, size, HTTP_STRINGS[HTTP_STR_SET_PREFIX])) &&
                 (!httpBodyContains(content, size, HTTP_STRINGS[HTTP_STR_REMOVE_TAG])) &&
                 (!httpBodyContains(content, size, HTTP_STRINGS[HTTP_STR_REMOVE_PREFIX]))))
            {
                httpSendHeader(HTTP_STRINGS[HTTP_STR_HTTP_400],
                    HTTP_STRINGS[HTTP_STR_TEXT_PLAIN], 0);
                httpFinishConnection();
                return;
            }

            uint16_t properties = httpDavRequestedProperties(content, size);
            httpResponseBegin();
            httpResponseAppend(HTTP_STRINGS[HTTP_STR_XML_DECL]);
            httpResponseAppend(HTTP_STRINGS[HTTP_STR_XML_PATCH_BEGIN]);
            httpAppendEncodedHref(httpURLPath, directory);
            httpResponseAppend(HTTP_STRINGS[HTTP_STR_XML_HREF_END]);
            httpDavAppendEmptyProperty(properties, HTTP_DAV_DISPLAYNAME,
                HTTP_STRINGS[HTTP_STR_DISPLAYNAME]);
            httpDavAppendEmptyProperty(properties, HTTP_DAV_RESOURCETYPE,
                HTTP_STRINGS[HTTP_STR_RESOURCETYPE]);
            httpDavAppendEmptyProperty(properties, HTTP_DAV_CONTENTLENGTH,
                HTTP_STRINGS[HTTP_STR_CONTENTLENGTH_PROP]);
            httpDavAppendEmptyProperty(properties, HTTP_DAV_CONTENTTYPE,
                HTTP_STRINGS[HTTP_STR_CONTENTTYPE_PROP]);
            httpDavAppendEmptyProperty(properties, HTTP_DAV_LASTMODIFIED,
                HTTP_STRINGS[HTTP_STR_LASTMODIFIED]);
            httpDavAppendEmptyProperty(properties, HTTP_DAV_CREATIONDATE,
                HTTP_STRINGS[HTTP_STR_CREATIONDATE]);
            httpDavAppendEmptyProperty(properties, HTTP_DAV_ETAG,
                HTTP_STRINGS[HTTP_STR_ETAG]);
            httpResponseAppend(HTTP_STRINGS[HTTP_STR_XML_PROP_FORBIDDEN]);
            httpResponseAppend(HTTP_STRINGS[HTTP_STR_XML_PROTECTED]);
            httpResponseAppend(HTTP_STRINGS[HTTP_STR_XML_PATCH_END]);
            if (httpResponseOverflow)
            {
                httpSendHeader(HTTP_STRINGS[HTTP_STR_HTTP_507],
                    HTTP_STRINGS[HTTP_STR_TEXT_PLAIN], 0);
            } else {
                int headerSize = snprintf(httpHeaderBuffer, PACKET_BUFFER_SIZE,
                    "%s%s%d\r\n%s%s%s",
                    HTTP_STRINGS[HTTP_STR_HTTP_207],
                    HTTP_STRINGS[HTTP_STR_CONTENT_LENGTH], httpResponseLength,
                    HTTP_STRINGS[HTTP_STR_CONTENT_TYPE],
                    HTTP_STRINGS[HTTP_STR_XML_CONTENT_TYPE],
                    HTTP_STRINGS[HTTP_STR_CONNECTION_CLOSE]);
                if ((headerSize > 0) &&
                    (headerSize < (int)PACKET_BUFFER_SIZE))
                {
                    httpSendData((const uint8_t*)httpHeaderBuffer, headerSize);
                    httpSendResponse();
                }
            }
        } else {
            httpSend404();
        }
    }

    // Close
    httpFinishConnection();
}

void httpPerformMkcol()
{
    if (SD.exists(httpURLPath))
    {
        httpSendHeader(HTTP_STRINGS[HTTP_STR_HTTP_405],
            HTTP_STRINGS[HTTP_STR_TEXT_PLAIN], 0);
    } else if (SD.mkdir(httpURLPath))
    {
        httpSendHeader(HTTP_STRINGS[HTTP_STR_HTTP_201],
            HTTP_STRINGS[HTTP_STR_TEXT_PLAIN], 0);
    } else {
        httpSendHeader(HTTP_STRINGS[HTTP_STR_HTTP_409],
            HTTP_STRINGS[HTTP_STR_TEXT_PLAIN], 0);
    }

    // Close
    httpFinishConnection();
}

bool httpPathIsCanonical(const char* path)
{
    if (*path != '/')
    {
        return false;
    }
    while (*path != 0)
    {
        if ((*path == '\\') ||
            ((*path == '/') && (path[1] == '/')) ||
            ((*path == '/') && (path[1] == '.') &&
             ((path[2] == 0) || (path[2] == '/'))) ||
            ((*path == '/') && (path[1] == '.') && (path[2] == '.') &&
             ((path[3] == 0) || (path[3] == '/'))))
        {
            return false;
        }
        ++path;
    }
    return true;
}

bool httpGetDestination(char* destination)
{
    const char* value = httpFindHeaderValue(httpHeaderBuffer,
        HTTP_STRINGS[HTTP_STR_DESTINATION]);
    if (value != 0)
    {
        // Obtain the encoded path
        char encoded[MAX_PATH];
        size_t length = 0;
        if (*value == '<')
        {
            ++value;
        }
        while ((value[length] != 0) && (value[length] != '\r') &&
            (value[length] != '\n') && (value[length] != '>'))
        {
            if (length >= (MAX_PATH - 1))
            {
                return false;
            }
            encoded[length] = value[length];
            ++length;
        }
        encoded[length] = 0;

        // Remove the "http://"
        const char* path = encoded;
        const char* scheme = strstr(encoded, "://");
        if (scheme != 0)
        {
            path = strchr(scheme + 3, '/');
            if (path == 0)
            {
                return false;
            }
        }
        if (*path != '/')
        {
            return false;
        }

        // Decode the URL from the Destination
        size_t pathLength = strcspn(path, "?#");
        if ((pathLength > 0) && (pathLength < MAX_PATH))
        {
            memcpy(destination, path, pathLength);
            destination[pathLength] = 0;
            pathLength = httpGetUrlPath(destination, destination);
            return (pathLength > 0) && httpPathIsCanonical(destination);
        }
    }
    return false;
}

bool httpPathIsDescendant(const char* path, const char* parent)
{
    size_t parentLength = strlen(parent);
    if ((parentLength == 0) || (strlen(path) <= parentLength) ||
        (path[parentLength] != '/'))
    {
        return false;
    }
    for (size_t i = 0; i < parentLength; ++i)
    {
        if (tolower((unsigned char)path[i]) !=
            tolower((unsigned char)parent[i]))
        {
            return false;
        }
    }
    return true;
}

bool httpDestinationParentExists(const char* destination)
{
    char parent[MAX_PATH];
    snprintf(parent, MAX_PATH, "%s", destination);
    char* separator = strrchr(parent, '/');
    if (separator == 0)
    {
        return false;
    }
    if (separator == parent)
    {
        parent[1] = 0;
    } else {
        *separator = 0;
    }

    File file = SD.open(parent, FILE_READ);
    bool exists = file && file.isDirectory();
    file.close();
    return exists;
}

bool httpExtractLockToken(const char* value, char* token, size_t tokenSize)
{
    if ((value == 0) || (tokenSize == 0))
    {
        return false;
    }

    while ((*value != 0) && (*value != '\r') && (*value != '\n'))
    {
        if (*value == '<')
        {
            const char* begin = ++value;
            while ((*value != 0) && (*value != '\r') &&
                (*value != '\n') && (*value != '>'))
            {
                ++value;
            }
            if (*value != '>')
            {
                return false;
            }

            size_t length = value - begin;
            bool supportedScheme =
                ((length > 16) &&
                 (strncmp(begin, "opaquelocktoken:", 16) == 0)) ||
                ((length > 9) && (strncmp(begin, "urn:uuid:", 9) == 0));
            if (supportedScheme && (length < tokenSize))
            {
                for (size_t i = 0; i < length; ++i)
                {
                    if (isspace((unsigned char)begin[i]))
                    {
                        return false;
                    }
                }
                memcpy(token, begin, length);
                token[length] = 0;
                return true;
            }
        }
        ++value;
    }
    return false;
}

bool httpLockDepthSupported()
{
    const char* depth = httpFindHeaderValue(httpHeaderBuffer,
        HTTP_STRINGS[HTTP_STR_DEPTH]);
    if (depth == 0)
    {
        return true;
    }
    if (*depth++ != '0')
    {
        return false;
    }
    while ((*depth == ' ') || (*depth == '\t'))
    {
        ++depth;
    }
    return (*depth == 0) || (*depth == '\r') || (*depth == '\n');
}

uint32_t httpLockPathHash(const char* path)
{
    uint32_t hash = 2166136261u;
    while (*path != 0)
    {
        hash ^= (uint8_t)*path++;
        hash *= 16777619u;
    }
    return hash;
}

void httpCreateLockToken(char* token, size_t tokenSize)
{
    uint32_t seconds = (uint32_t)now();
    uint32_t ticks = millis();
    uint32_t counter = ++httpLockTokenCounter;
    uint32_t hash = httpLockPathHash(httpURLPath);
    snprintf(token, tokenSize,
        "opaquelocktoken:%08lX-%04lX-%04lX-%04lX-%04lX%08lX",
        (unsigned long)seconds,
        (unsigned long)(ticks >> 16),
        (unsigned long)(0x4000u | (hash & 0x0FFFu)),
        (unsigned long)(0x8000u | ((hash >> 12) & 0x3FFFu)),
        (unsigned long)(ticks & 0xFFFFu),
        (unsigned long)counter);
}

void httpSendLockResponse(const char* code, const char* token,
    bool includeLockToken)
{
    httpResponseBegin();
    httpResponseAppend(HTTP_STRINGS[HTTP_STR_XML_DECL]);
    httpResponseAppend(HTTP_STRINGS[HTTP_STR_XML_LOCK_BEGIN]);
    httpAppendXmlEscaped(token);
    httpResponseAppend(HTTP_STRINGS[HTTP_STR_XML_LOCK_ROOT]);
    httpAppendEncodedHref(httpURLPath, false);
    httpResponseAppend(HTTP_STRINGS[HTTP_STR_XML_LOCK_END]);

    if (httpResponseOverflow)
    {
        httpSendHeader(HTTP_STRINGS[HTTP_STR_HTTP_507],
            HTTP_STRINGS[HTTP_STR_TEXT_PLAIN], 0);
        return;
    }

    int headerSize;
    if (includeLockToken)
    {
        headerSize = snprintf(httpHeaderBuffer, PACKET_BUFFER_SIZE,
            "%s%s\r\nLock-Token: <%s>\r\nTimeout: Infinite\r\n"
            "Cache-Control: no-store\r\n%s%d\r\n%s%s%s",
            HTTP_STRINGS[HTTP_STR_HTTP_PREFIX], code, token,
            HTTP_STRINGS[HTTP_STR_CONTENT_LENGTH], httpResponseLength,
            HTTP_STRINGS[HTTP_STR_CONTENT_TYPE],
            HTTP_STRINGS[HTTP_STR_XML_CONTENT_TYPE],
            HTTP_STRINGS[HTTP_STR_CONNECTION_CLOSE]);
    } else {
        headerSize = snprintf(httpHeaderBuffer, PACKET_BUFFER_SIZE,
            "%s%s\r\nTimeout: Infinite\r\nCache-Control: no-store\r\n"
            "%s%d\r\n%s%s%s",
            HTTP_STRINGS[HTTP_STR_HTTP_PREFIX], code,
            HTTP_STRINGS[HTTP_STR_CONTENT_LENGTH], httpResponseLength,
            HTTP_STRINGS[HTTP_STR_CONTENT_TYPE],
            HTTP_STRINGS[HTTP_STR_XML_CONTENT_TYPE],
            HTTP_STRINGS[HTTP_STR_CONNECTION_CLOSE]);
    }
    if ((headerSize > 0) && (headerSize < (int)PACKET_BUFFER_SIZE))
    {
        httpSendData((const uint8_t*)httpHeaderBuffer, headerSize);
        httpSendResponse();
    }
}

int httpLockTargetType()
{
    File file = SD.open(httpURLPath, FILE_READ);
    if (!file)
    {
        return -1;
    }
    int type = file.isDirectory() ? 0 : 1;
    file.close();
    return type;
}

void httpPerformLock(uint8_t* content, size_t size)
{
    if (!httpPathIsCanonical(httpURLPath) ||
        (strcmp(httpURLPath, "/") == 0))
    {
        httpSendHeader(HTTP_STRINGS[HTTP_STR_HTTP_403],
            HTTP_STRINGS[HTTP_STR_TEXT_PLAIN], 0);
    } else if (httpUploadBytesWritten >= CONTENT_BUFFER_SIZE)
    {
        httpSendHeader(HTTP_STRINGS[HTTP_STR_HTTP_413],
            HTTP_STRINGS[HTTP_STR_TEXT_PLAIN], 0);
    } else if (httpUploadBytesWritten == 0)
    {
        char token[64];
        const char* ifValue = httpFindHeaderValue(httpHeaderBuffer,
            HTTP_STRINGS[HTTP_STR_IF]);
        if (!httpExtractLockToken(ifValue, token, sizeof(token)))
        {
            httpSendHeader(HTTP_STRINGS[HTTP_STR_HTTP_400],
                HTTP_STRINGS[HTTP_STR_TEXT_PLAIN], 0);
        } else if (!SD.exists(httpURLPath))
        {
            httpSend404();
        } else {
            int targetType = httpLockTargetType();
            if (targetType < 0)
            {
                httpSendHeader(HTTP_STRINGS[HTTP_STR_HTTP_507],
                    HTTP_STRINGS[HTTP_STR_TEXT_PLAIN], 0);
            } else if (targetType == 0)
            {
                httpSendHeader(HTTP_STRINGS[HTTP_STR_HTTP_405],
                    HTTP_STRINGS[HTTP_STR_TEXT_PLAIN], 0);
            } else {
                // This compatibility shim accepts any syntactically valid token.
                httpSendLockResponse(HTTP_STRINGS[HTTP_STR_HTTP_200], token, false);
            }
        }
    } else if (!httpLockDepthSupported() ||
        !httpBodyContains(content, size, HTTP_STRINGS[HTTP_STR_LOCKINFO]) ||
        !httpBodyContains(content, size, HTTP_STRINGS[HTTP_STR_EXCLUSIVE]) ||
        !httpBodyContains(content, size, HTTP_STRINGS[HTTP_STR_WRITE]))
    {
        httpSendHeader(HTTP_STRINGS[HTTP_STR_HTTP_400],
            HTTP_STRINGS[HTTP_STR_TEXT_PLAIN], 0);
    } else {
        bool created = !SD.exists(httpURLPath);
        int targetType = created ? 1 : httpLockTargetType();
        if (!created && (targetType < 0))
        {
            httpSendHeader(HTTP_STRINGS[HTTP_STR_HTTP_507],
                HTTP_STRINGS[HTTP_STR_TEXT_PLAIN], 0);
        } else if (!created && (targetType == 0))
        {
            httpSendHeader(HTTP_STRINGS[HTTP_STR_HTTP_405],
                HTTP_STRINGS[HTTP_STR_TEXT_PLAIN], 0);
        } else if (created && !httpDestinationParentExists(httpURLPath))
        {
            httpSendHeader(HTTP_STRINGS[HTTP_STR_HTTP_409],
                HTTP_STRINGS[HTTP_STR_TEXT_PLAIN], 0);
        } else {
            bool ready = true;
            if (created)
            {
                File placeholder = SD.open(httpURLPath, FILE_WRITE_BEGIN);
                ready = placeholder;
                placeholder.close();
            }
            if (!ready)
            {
                httpSendHeader(HTTP_STRINGS[HTTP_STR_HTTP_507],
                    HTTP_STRINGS[HTTP_STR_TEXT_PLAIN], 0);
            } else {
                char token[64];
                httpCreateLockToken(token, sizeof(token));
                httpSendLockResponse(created ?
                    HTTP_STRINGS[HTTP_STR_HTTP_201] :
                    HTTP_STRINGS[HTTP_STR_HTTP_200], token, true);
            }
        }
    }

    httpFinishConnection();
}

void httpPerformUnlock()
{
    char token[64];
    const char* value = httpFindHeaderValue(httpHeaderBuffer,
        HTTP_STRINGS[HTTP_STR_LOCK_TOKEN]);
    if (!httpPathIsCanonical(httpURLPath) ||
        (strcmp(httpURLPath, "/") == 0))
    {
        httpSendHeader(HTTP_STRINGS[HTTP_STR_HTTP_403],
            HTTP_STRINGS[HTTP_STR_TEXT_PLAIN], 0);
    } else if (!httpExtractLockToken(value, token, sizeof(token)))
    {
        httpSendHeader(HTTP_STRINGS[HTTP_STR_HTTP_400],
            HTTP_STRINGS[HTTP_STR_TEXT_PLAIN], 0);
    } else {
        // Tokens are advisory: no lock table is maintained or enforced.
        httpSendText(HTTP_STRINGS[HTTP_STR_HTTP_204]);
    }
    httpFinishConnection();
}

void httpQueueData(const uint8_t* data, size_t size, bool countGet)
{
    httpTxData = data;
    httpTxRemaining = size;
    httpTxCountGet = countGet;
    httpTxAcknowledged = false;
    httpTxFailed = false;
    httpTxProgress = millis();
    httpTxPhase = size > 0 ? HTTP_TX_COMMAND : HTTP_TX_IDLE;
}

void httpQueueHeader(const char* code, const char* type, uint64_t length)
{
    char lengthText[21];
    int size = snprintf(httpHeaderBuffer, PACKET_BUFFER_SIZE,
        "%s%s\r\n%s%s\r\n%s%s\r\n%s",
        HTTP_STRINGS[HTTP_STR_HTTP_PREFIX], code,
        HTTP_STRINGS[HTTP_STR_CONTENT_LENGTH], menuFormatUnsigned64(lengthText, length),
        HTTP_STRINGS[HTTP_STR_CONTENT_TYPE], type,
        HTTP_STRINGS[HTTP_STR_CONNECTION_CLOSE]);
    if ((size > 0) && (size < (int)PACKET_BUFFER_SIZE))
    {
        httpQueueData((const uint8_t*)httpHeaderBuffer, size);
    } else {
        httpTxFailed = true;
    }
}

// Keep ESP command waits and UART backpressure outside the filesystem walker.
void httpServiceSend()
{
    if (httpTxPhase != HTTP_TX_IDLE)
    {
        if ((millis() - httpTxProgress) >= 3000)
        {
            httpTxFailed = true;
        }
        if (!httpTxFailed)
        {
            switch (httpTxPhase)
            {
                case HTTP_TX_COMMAND :
                    httpTxPacketSize = httpTxRemaining < MAX_TX_PACKET_SIZE ?
                        httpTxRemaining : MAX_TX_PACKET_SIZE;
                    httpTxWritten = 0;
                    httpTxAcknowledged = false;
                    Serial8.print(HTTP_STRINGS[HTTP_STR_AT_SEND]);
                    Serial8.print(httpActiveConnection);
                    Serial8.print(',');
                    Serial8.println(httpTxPacketSize);
                    httpTxPhase = HTTP_TX_PROMPT;
                    httpTxProgress = millis();
                    break;
                case HTTP_TX_WRITE :
                {
                    size_t count = Serial8.availableForWrite();
                    if (count > 256)
                    {
                        count = 256;
                    }
                    if (count > (httpTxPacketSize - httpTxWritten))
                    {
                        count = httpTxPacketSize - httpTxWritten;
                    }
                    if (count > 0)
                    {
                        size_t written = Serial8.write(httpTxData + httpTxWritten, count);
                        httpTxWritten += written;
                        if (written > 0)
                        {
                            httpTxProgress = millis();
                        }
                    }
                    if (httpTxWritten == httpTxPacketSize)
                    {
                        httpTxPhase = HTTP_TX_ACK;
                    }
                    break;
                }
                case HTTP_TX_ACK :
                    if (httpTxAcknowledged)
                    {
                        if (httpTxCountGet)
                        {
                            httpWorkspace.bytes += httpTxPacketSize;
                            httpUpdateServerStatus(HTTP_ACTION_GET, httpTxPacketSize);
                        }
                        httpTxData += httpTxPacketSize;
                        httpTxRemaining -= httpTxPacketSize;
                        httpTxPhase = ((httpTxRemaining > 0) && !httpJobAborted) ?
                            HTTP_TX_COMMAND : HTTP_TX_IDLE;
                        httpTxProgress = millis();
                    }
                    break;
                default :
                    break;
            }
        }
        if (httpTxFailed)
        {
            httpTxPhase = HTTP_TX_IDLE;
        }
    }
}

void httpRefreshLiveStatus()
{
    if (httpProgressDirty &&
        ((millis() - httpLastRedraw) >= HTTP_REDRAW_INTERVAL_MS))
    {
        httpLastRedraw = millis();
        httpProgressDirty = false;
        char kilobytes[MENU_KILOBYTE_TEXT_SIZE];
        menuFormatKilobytes(kilobytes, sizeof(kilobytes),
            httpJobAction != HTTP_ACTION_UNKNOWN ? httpWorkspace.bytes : httpUploadBytesWritten);
        if (httpJobAction != HTTP_ACTION_UNKNOWN)
        {
            const char* operation = httpJobAction == HTTP_ACTION_COPY ? "COPY" :
                httpJobAction == HTTP_ACTION_MOVE ? "MOVE" :
                httpJobAction == HTTP_ACTION_DELETE ? "DELETE" :
                httpJobAction == HTTP_ACTION_PROPFIND ? "PROPFIND" : "GET";
            const char* result = httpJobPhase != HTTP_JOB_IDLE ? "" :
                httpJobAborted ? " Stopped" : httpJobFailed ? " Failed" : " Done";
            snprintf(httpOperationStatus, sizeof(httpOperationStatus),
                " > %s%s %lu items %s", operation, result,
                (unsigned long)httpWorkspace.entries, kilobytes);
        } else if (httpAction == HTTP_ACTION_PUT)
        {
            snprintf(httpOperationStatus, sizeof(httpOperationStatus),
                " > PUT %s", kilobytes);
        }
        if ((httpJobAction != HTTP_ACTION_UNKNOWN) || (httpAction == HTTP_ACTION_PUT))
        {
            const char* path = httpJobAction != HTTP_ACTION_UNKNOWN ?
                httpWorkspace.tree.path : httpURLPath;
            strcpy(httpOperationPath, path);
        }
        menuRedraw = true;
    }
}

void httpBeginJob()
{
    httpTree.close();
    httpCopyFile.close();
    memset(&httpWorkspace, 0, sizeof(httpWorkspace));
    httpJobAction = httpAction;
    httpWalkAction = HTTP_WALK_HTML;
    httpJobFailed = false;
    httpJobAborted = false;
    httpJobStreamed = false;
    httpTxFailed = false;
    httpJobPhase = HTTP_JOB_WALK;
    httpProgressDirty = true;
}

void httpJobError()
{
    httpTree.close();
    httpCopyFile.close();
    httpJobFailed = true;
    // Release the source walk before reusing its paths for rollback.
    if ((httpJobAction == HTTP_ACTION_COPY) &&
        (httpWalkAction == HTTP_WALK_COPY) &&
        SD.exists(httpWorkspace.destinationRoot) &&
        httpTree.begin(&httpWorkspace.tree, &SD.sdfs,
            httpWorkspace.destinationRoot, -1))
    {
        httpWalkAction = HTTP_WALK_ROLLBACK;
        httpJobPhase = HTTP_JOB_WALK;
    } else {
        httpJobPhase = httpJobStreamed ? HTTP_JOB_FINISH : HTTP_JOB_RESULT;
    }
    httpProgressDirty = true;
}

void httpAbortJob()
{
    if ((httpJobPhase != HTTP_JOB_IDLE) && !httpJobAborted)
    {
        if (httpTxPhase == HTTP_TX_COMMAND)
        {
            httpTxPhase = HTTP_TX_IDLE;
        }
        httpJobAborted = true;
        if (httpWalkAction != HTTP_WALK_ROLLBACK)
        {
            httpJobError();
        }
    }
}

void httpStartCopyMove()
{
    httpWorkspace.entries = 0;
    httpWalkAction = HTTP_WALK_COPY;
    if (httpJobAction == HTTP_ACTION_MOVE)
    {
        httpJobFailed = !SD.rename(httpURLPath, httpWorkspace.destinationRoot);
        httpJobPhase = HTTP_JOB_RESULT;
    } else if (httpTree.begin(&httpWorkspace.tree, &SD.sdfs,
        httpURLPath, httpJobDepth))
    {
        httpJobPhase = HTTP_JOB_WALK;
    } else {
        httpJobError();
    }
}

bool httpSetCopyDestination()
{
    int length = snprintf(httpWorkspace.destinationPath, MAX_PATH, "%s%s",
        httpWorkspace.destinationRoot,
        httpWorkspace.tree.path + httpWorkspace.tree.rootLength);
    return (length > 0) && (length < MAX_PATH);
}

void httpServiceWalk()
{
    http_tree_event_t event = httpTree.step();
    if (event == HTTP_TREE_ENTRY)
    {
        httpProgressDirty = true;
        if (httpWalkAction == HTTP_WALK_COPY)
        {
            if (!httpSetCopyDestination())
            {
                httpJobError();
            } else if (httpTree.entry.isDirectory())
            {
                if (!SD.mkdir(httpWorkspace.destinationPath))
                {
                    httpJobError();
                }
            } else if (httpCopyFile.open(&SD.sdfs,
                httpWorkspace.destinationPath, O_WRONLY | O_CREAT | O_TRUNC))
            {
                httpJobPhase = HTTP_JOB_COPY_FILE;
            } else {
                httpJobError();
            }
        } else if ((httpWalkAction == HTTP_WALK_DAV) &&
            (httpWorkspace.tree.level > 0))
        {
            httpResponseBegin();
            httpDavAppendResponse(httpTree.entry, httpWorkspace.tree.path,
                httpJobProperties, httpJobPropertyNames);
            if (httpResponseOverflow)
            {
                httpJobError();
            } else {
                ++httpWorkspace.entries;
                httpQueueData(httpContentBuffer, httpResponseLength);
            }
        } else if ((httpWalkAction == HTTP_WALK_HTML) &&
            (httpWorkspace.tree.level > 0))
        {
            httpResponseAppend(HTTP_STRINGS[HTTP_STR_HTML_LINK]);
            httpResponseAppend(httpWorkspace.tree.path);
            httpResponseAppend(HTTP_STRINGS[HTTP_STR_HREF_END]);
            httpResponseAppend(httpWorkspace.tree.name);
            httpResponseAppend(HTTP_STRINGS[HTTP_STR_HTML_LINK_END]);
            ++httpWorkspace.entries;
            if (httpResponseOverflow)
            {
                httpJobError();
            }
        }
    } else if (event == HTTP_TREE_EXIT)
    {
        if ((httpWalkAction == HTTP_WALK_DELETE) ||
            (httpWalkAction == HTTP_WALK_REPLACE) ||
            (httpWalkAction == HTTP_WALK_ROLLBACK))
        {
            bool removed = httpTree.removeEntry();
            if (!removed)
            {
                httpJobError();
            } else {
                ++httpWorkspace.entries;
            }
        } else if (httpWalkAction == HTTP_WALK_COPY)
        {
            ++httpWorkspace.entries;
        }
        httpProgressDirty = true;
    } else if (event == HTTP_TREE_DONE)
    {
        if (httpWalkAction == HTTP_WALK_REPLACE)
        {
            httpStartCopyMove();
        } else if (httpWalkAction == HTTP_WALK_DAV)
        {
            httpJobPhase = HTTP_JOB_DAV_END;
        } else if (httpWalkAction == HTTP_WALK_HTML)
        {
            httpResponseAppend(HTTP_STRINGS[HTTP_STR_HTML_END]);
            if (httpResponseOverflow)
            {
                httpJobError();
            } else {
                httpQueueHeader(HTTP_STRINGS[HTTP_STR_HTTP_200],
                    HTTP_STRINGS[HTTP_STR_TEXT_HTML], httpResponseLength);
                httpJobStreamed = true;
                httpJobPhase = HTTP_JOB_HTML_BODY;
            }
        } else {
            httpJobPhase = HTTP_JOB_RESULT;
        }
    } else if (event == HTTP_TREE_ERROR)
    {
        httpJobError();
    }
}

void httpServiceJob()
{
    if (httpTxPhase != HTTP_TX_IDLE)
    {
        httpServiceSend();
    } else if (httpTxFailed && !httpJobAborted)
    {
        httpJobAborted = true;
        httpJobError();
    } else {
        switch (httpJobPhase)
        {
            case HTTP_JOB_WALK :
                httpServiceWalk();
                break;
            case HTTP_JOB_COPY_FILE :
                if (httpTree.entry.available64() > 0)
                {
                    int count = httpTree.entry.read(httpPacketBuffer, HTTP_COPY_BLOCK_SIZE);
                    if ((count > 0) &&
                        (httpCopyFile.write(httpPacketBuffer, count) == (size_t)count))
                    {
                        httpWorkspace.bytes += count;
                        httpProgressDirty = true;
                    } else {
                        httpJobError();
                    }
                } else if (httpTree.entry.getError() || !httpCopyFile.sync())
                {
                    httpJobError();
                } else {
                    httpCopyFile.close();
                    httpJobPhase = HTTP_JOB_WALK;
                }
                break;
            case HTTP_JOB_DOWNLOAD :
                if (httpTree.entry.available64() > 0)
                {
                    int count = httpTree.entry.read(httpContentBuffer, MAX_TX_PACKET_SIZE);
                    if (count > 0)
                    {
                        httpQueueData(httpContentBuffer, count, true);
                    } else {
                        httpJobError();
                    }
                } else if (httpTree.entry.getError())
                {
                    httpJobError();
                } else {
                    httpJobPhase = HTTP_JOB_FINISH;
                }
                break;
            case HTTP_JOB_HTML_BODY :
                if (httpJobSendBody)
                {
                    httpQueueData(httpContentBuffer, httpResponseLength, true);
                }
                httpJobPhase = HTTP_JOB_FINISH;
                break;
            case HTTP_JOB_DAV_ROOT :
                httpResponseBegin();
                httpResponseAppend(HTTP_STRINGS[HTTP_STR_XML_DECL]);
                httpResponseAppend(HTTP_STRINGS[HTTP_STR_XML_MULTI_BEGIN]);
                httpDavAppendResponse(httpTree.entry, httpWorkspace.tree.path,
                    httpJobProperties, httpJobPropertyNames);
                if (httpResponseOverflow)
                {
                    httpJobError();
                } else {
                    ++httpWorkspace.entries;
                    httpQueueData(httpContentBuffer, httpResponseLength);
                    httpJobPhase = HTTP_JOB_WALK;
                }
                break;
            case HTTP_JOB_DAV_END :
                httpResponseBegin();
                httpResponseAppend(HTTP_STRINGS[HTTP_STR_XML_MULTI_END]);
                httpQueueData(httpContentBuffer, httpResponseLength);
                httpJobPhase = HTTP_JOB_FINISH;
                break;
            case HTTP_JOB_RESULT :
                if (!httpJobAborted)
                {
                    const char* code = httpJobFailed ? HTTP_STRINGS[HTTP_STR_HTTP_507] :
                        ((httpJobAction == HTTP_ACTION_COPY) ||
                         (httpJobAction == HTTP_ACTION_MOVE)) && httpJobCreated ?
                        HTTP_STRINGS[HTTP_STR_HTTP_201] : HTTP_STRINGS[HTTP_STR_HTTP_204];
                    if (code == HTTP_STRINGS[HTTP_STR_HTTP_204])
                    {
                        httpQueueData((const uint8_t*)code, strlen(code));
                    } else {
                        httpQueueHeader(code, HTTP_STRINGS[HTTP_STR_TEXT_PLAIN], 0);
                    }
                }
                httpJobPhase = HTTP_JOB_FINISH;
                break;
            case HTTP_JOB_FINISH :
                httpTree.close();
                httpCopyFile.close();
                httpJobPhase = HTTP_JOB_IDLE;
                httpProgressDirty = true;
                httpFinishConnection();
                if (httpJobStreamed || httpJobAborted)
                {
                    // Close-delimited DAV output must end with the socket.
                    httpCloseConnection();
                }
                break;
            default :
                break;
        }
    }
#ifdef HDMI_CDC_OUTPUT
    hdmiSubLoop();
#endif
}

void httpPerformCopyMove(bool move)
{
    char destination[MAX_PATH];
    const char* depthValue = httpFindHeaderValue(httpHeaderBuffer,
        HTTP_STRINGS[HTTP_STR_DEPTH]);
    bool validDepth = move || (depthValue == 0) || (*depthValue == '0') ||
        (tolower((unsigned char)*depthValue) == 'i');
    if (!validDepth || !httpGetDestination(destination))
    {
        httpSendHeader(HTTP_STRINGS[HTTP_STR_HTTP_400],
            HTTP_STRINGS[HTTP_STR_TEXT_PLAIN], 0);
    } else if (!SD.exists(httpURLPath))
    {
        httpSend404();
    } else if (!httpPathIsCanonical(httpURLPath) ||
        (strcmp(httpURLPath, "/") == 0) ||
        (stricmp(httpURLPath, destination) == 0) ||
        httpPathIsDescendant(destination, httpURLPath) ||
        httpPathIsDescendant(httpURLPath, destination))
    {
        httpSendHeader(HTTP_STRINGS[HTTP_STR_HTTP_403],
            HTTP_STRINGS[HTTP_STR_TEXT_PLAIN], 0);
    } else if (!httpDestinationParentExists(destination))
    {
        httpSendHeader(HTTP_STRINGS[HTTP_STR_HTTP_409],
            HTTP_STRINGS[HTTP_STR_TEXT_PLAIN], 0);
    } else {
        bool destinationExists = SD.exists(destination);
        const char* overwrite = httpFindHeaderValue(httpHeaderBuffer,
            HTTP_STRINGS[HTTP_STR_OVERWRITE]);
        if (destinationExists && (overwrite != 0) &&
            (toupper((unsigned char)*overwrite) == 'F'))
        {
            httpSendHeader(HTTP_STRINGS[HTTP_STR_HTTP_412],
                HTTP_STRINGS[HTTP_STR_TEXT_PLAIN], 0);
        } else {
            httpBeginJob();
            strcpy(httpWorkspace.destinationRoot, destination);
            httpJobCreated = !destinationExists;
            httpJobDepth = ((depthValue != 0) && (*depthValue == '0')) ? 0 : -1;
            if (destinationExists)
            {
                httpWalkAction = HTTP_WALK_REPLACE;
                if (!httpTree.begin(&httpWorkspace.tree, &SD.sdfs, destination, -1))
                {
                    httpJobError();
                }
            } else {
                httpStartCopyMove();
            }
        }
    }
    if (httpJobPhase == HTTP_JOB_IDLE)
    {
        httpFinishConnection();
    }
}

void httpPerformMove()
{
    httpPerformCopyMove(true);
}

void httpPerformCopy()
{
    httpPerformCopyMove(false);
}

void httpPerformDelete()
{
    if (!httpPathIsCanonical(httpURLPath) || (strcmp(httpURLPath, "/") == 0))
    {
        httpSendHeader(HTTP_STRINGS[HTTP_STR_HTTP_403],
            HTTP_STRINGS[HTTP_STR_TEXT_PLAIN], 0);
        httpFinishConnection();
    } else if (!SD.exists(httpURLPath))
    {
        httpSendText(HTTP_STRINGS[HTTP_STR_HTTP_204]);
        httpFinishConnection();
    } else {
        httpBeginJob();
        httpWalkAction = HTTP_WALK_DELETE;
        if (!httpTree.begin(&httpWorkspace.tree, &SD.sdfs, httpURLPath, -1))
        {
            httpJobError();
        }
    }
}

void httpFinishPut()
{
    // Close the file, and return status
    if (httpUploadFile)
    {
        httpUploadFile.close();
        if (httpUploadCreated)
        {
            httpSendHeader(HTTP_STRINGS[HTTP_STR_HTTP_201],
                HTTP_STRINGS[HTTP_STR_TEXT_PLAIN], 0);
        } else {
            httpSendText(HTTP_STRINGS[HTTP_STR_HTTP_204]);
        }
    } else {
        httpSendHeader(HTTP_STRINGS[HTTP_STR_HTTP_507],
            HTTP_STRINGS[HTTP_STR_TEXT_PLAIN], 0);
    }

    // Close
    httpFinishConnection();

    // Update server status
    httpUpdateServerStatus(HTTP_ACTION_PUT, httpUploadBytesWritten);
}

void httpContinuePut(uint8_t* data, size_t size)
{
    if ((size > 0) && httpUploadFile)
    {
        size_t bytesWritten = httpUploadFile.write(data, size);
#ifdef HDMI_CDC_OUTPUT
        hdmiSubLoop();
#endif
        httpUploadBytesWritten += bytesWritten;
        httpProgressDirty = true;
        if (bytesWritten != size)
        {
            // Close the file on write error
            httpUploadFile.close();
        }
    }
    if (size < httpUploadContentLength)
    {
        httpUploadContentLength -= size;
    } else {
        httpUploadContentLength = 0;
        httpFinishPut();
    }
}

void httpPerformPut(size_t contentLength, uint8_t* data, size_t size)
{
    // Prepare to receive data
    httpUploadBytesWritten = 0;
    httpUploadContentLength = contentLength;

    // Determine if the file exists, or is being overwritten
    if (SD.exists(httpURLPath))
    {
        bool validPath = false;
        httpUploadCreated = false;
        httpUploadFile = SD.open(httpURLPath, FILE_READ);
        if (httpUploadFile)
        {
            if (!httpUploadFile.isDirectory())
            {
                validPath = true;
            }
            httpUploadFile.close();
        }
        if (!validPath)
        {
            httpSendHeader(HTTP_STRINGS[HTTP_STR_HTTP_405],
                HTTP_STRINGS[HTTP_STR_TEXT_PLAIN], 0);

            // Close
            httpFinishConnection();

            // Update server status
            httpUpdateServerStatus(HTTP_ACTION_PUT, 0);
            return;
        }
    } else {
        httpUploadCreated = true;
    }

    // Open the file for writing
    httpUploadFile = SD.open(httpURLPath, FILE_WRITE_BEGIN);
    if (httpUploadFile && !httpUploadCreated)
    {
        httpUploadFile.seek(0, SeekSet);
        httpUploadFile.truncate();
    }

    // Windows WebClient commonly waits for this interim response before it
    // transmits the request body
    if ((contentLength > size) &&
        (httpFindHeaderValue(httpHeaderBuffer, HTTP_STRINGS[HTTP_STR_EXPECT]) != 0))
    {
        httpSendText(HTTP_STRINGS[HTTP_STR_HTTP_100]);
    }

    // Write any existing content
    httpContinuePut(data, size);
}

void httpFinishAction()
{
    switch (httpAction)
    {
        case HTTP_ACTION_OPTIONS :
            httpPerformOptions();
            break;
        case HTTP_ACTION_GET :
            httpPerformGet(true);
            break;
        case HTTP_ACTION_HEAD :
            httpPerformGet(false);
            break;
        case HTTP_ACTION_LOCK :
            httpPerformLock(httpContentBuffer, httpUploadBytesWritten);
            break;
        case HTTP_ACTION_UNLOCK :
            httpPerformUnlock();
            break;
        case HTTP_ACTION_PROPFIND :
            httpPerformPropfind(httpContentBuffer, httpUploadBytesWritten);
            break;
        case HTTP_ACTION_PROPPATCH :
            httpPerformProppatch(httpContentBuffer, httpUploadBytesWritten);
            break;
        case HTTP_ACTION_NOT_IMPLEMENTED :
            httpSendNotImplemented();
            httpFinishConnection();
            break;
        case HTTP_ACTION_MKCOL :
            httpPerformMkcol();
            break;
        case HTTP_ACTION_MOVE :
            httpPerformMove();
            break;
        case HTTP_ACTION_COPY :
            httpPerformCopy();
            break;
        case HTTP_ACTION_DELETE :
            httpPerformDelete();
            break;
        default :
            // Unknown action, and close
            httpSend404();
            httpFinishConnection();
            break;
    }
}

void httpContinueAction(uint8_t* data, size_t size)
{
    // Write data into buffer
    if ((size > 0) && (httpUploadBytesWritten < CONTENT_BUFFER_SIZE))
    {
        size_t bytesWritten;
        if (size < (CONTENT_BUFFER_SIZE - httpUploadBytesWritten))
        {
            bytesWritten = size;
        } else {
            bytesWritten = (CONTENT_BUFFER_SIZE - httpUploadBytesWritten);
        }
        memcpy(&(httpContentBuffer[httpUploadBytesWritten]), data, bytesWritten);
        httpUploadBytesWritten += bytesWritten;
        httpProgressDirty = true;
    }
    if (size < httpUploadContentLength)
    {
        httpUploadContentLength -= size;
    } else {
        httpUploadContentLength = 0;
        httpFinishAction();
    }
}

void httpPerformAction(size_t contentLength, uint8_t* data, size_t size)
{
    // Prepare to receive data
    httpUploadBytesWritten = 0;
    httpUploadContentLength = contentLength;

    // Windows WebClient may wait for this response before sending LOCK XML.
    if ((httpAction == HTTP_ACTION_LOCK) && (contentLength > size) &&
        (httpFindHeaderValue(httpHeaderBuffer,
            HTTP_STRINGS[HTTP_STR_EXPECT]) != 0))
    {
        httpSendText(HTTP_STRINGS[HTTP_STR_HTTP_100]);
    }

    // Write any existing content
    httpContinueAction(data, size);
}

char* httpGetAction(void* action)
{
    http_action_t* httpAction = (http_action_t*)action;
    char* request = (char*)httpPacketBuffer;
    switch (httpPacketBuffer[0])
    {
        case 'C' :
            if (strncmp(HTTP_STRINGS[HTTP_STR_COPY], (const char*)httpPacketBuffer, 5) == 0)
            {
                *httpAction = HTTP_ACTION_COPY;
                return request + 5;
            }
            break;
        case 'D' :
            if (strncmp(HTTP_STRINGS[HTTP_STR_DELETE], (const char*)httpPacketBuffer, 7) == 0)
            {
                *httpAction = HTTP_ACTION_DELETE;
                return request + 7;
            }
            break;
        case 'G' :
            if (strncmp(HTTP_STRINGS[HTTP_STR_GET], (const char*)httpPacketBuffer, 4) == 0)
            {
                *httpAction = HTTP_ACTION_GET;
                return request + 4;
            }
            break;
        case 'H' :
            if (strncmp(HTTP_STRINGS[HTTP_STR_HEAD], (const char*)httpPacketBuffer, 5) == 0)
            {
                *httpAction = HTTP_ACTION_HEAD;
                return request + 5;
            }
            break;
        case 'L' :
            if (strncmp(HTTP_STRINGS[HTTP_STR_LOCK],
                (const char*)httpPacketBuffer, 5) == 0)
            {
                *httpAction = HTTP_ACTION_LOCK;
                return request + 5;
            }
            break;
        case 'M' :
            if (strncmp(HTTP_STRINGS[HTTP_STR_MOVE], (const char*)httpPacketBuffer, 5) == 0)
            {
                *httpAction = HTTP_ACTION_MOVE;
                return request + 5;
            } else if (strncmp(HTTP_STRINGS[HTTP_STR_MKCOL], (const char*)httpPacketBuffer, 6) == 0)
            {
                *httpAction = HTTP_ACTION_MKCOL;
                return request + 6;
            }
            break;
        case 'O' :
            if (strncmp(HTTP_STRINGS[HTTP_STR_OPTIONS], (const char*)httpPacketBuffer, 8) == 0)
            {
                *httpAction = HTTP_ACTION_OPTIONS;
                return request + 8;
            }
            break;
        case 'P' :
            if (strncmp(HTTP_STRINGS[HTTP_STR_PUT], (const char*)httpPacketBuffer, 4) == 0)
            {
                *httpAction = HTTP_ACTION_PUT;
                return request + 4;
            } else if (strncmp(HTTP_STRINGS[HTTP_STR_PROPFIND], (const char*)httpPacketBuffer, 9) == 0)
            {
                *httpAction = HTTP_ACTION_PROPFIND;
                return request + 9;
            } else if (strncmp(HTTP_STRINGS[HTTP_STR_PROPPATCH], (const char*)httpPacketBuffer, 10) == 0)
            {
                *httpAction = HTTP_ACTION_PROPPATCH;
                return request + 10;
            }
            break;
        case 'U' :
            if (strncmp(HTTP_STRINGS[HTTP_STR_UNLOCK],
                (const char*)httpPacketBuffer, 7) == 0)
            {
                *httpAction = HTTP_ACTION_UNLOCK;
                return request + 7;
            }
            break;
        default :
            break;
    }
    *httpAction = HTTP_ACTION_NOT_IMPLEMENTED;
    char* path = strchr(request, ' ');
    return (path == 0) ? request : path + 1;
}

void httpProcessPacket()
{
    if (httpAction != HTTP_ACTION_UNKNOWN)
    {
        switch (httpAction)
        {
            case HTTP_ACTION_PUT :
                httpContinuePut(httpPacketBuffer, httpPacketBufferIndex);
                break;
            default :
                httpContinueAction(httpPacketBuffer, httpPacketBufferIndex);
                break;
        }
    } else {
        // Find end of the HTTP header
        httpJobAction = HTTP_ACTION_UNKNOWN;
        httpOperationStatus[0] = 0;
        httpOperationPath[0] = 0;
        httpProgressDirty = true;
        uint8_t* content = (uint8_t*)strnstr((const char*)httpPacketBuffer,
            "\r\n\r\n", httpPacketBufferIndex);
        if (content != 0)
        {
            *content = 0;
            content += 4;
            char* path = httpGetAction(&httpAction);
            if (httpAction != HTTP_ACTION_UNKNOWN)
            {
                char* ptr = strstr(path, " ");
                if (ptr != 0)
                {
                    // Decode the URL from the header
                    *ptr = 0;
                    httpGetUrlPath(httpURLPath, path);

                    // Store the HTTP header
                    snprintf(httpHeaderBuffer, PACKET_BUFFER_SIZE, "%s", ptr + 1);

                    // Obtain the length of content
                    size_t contentLength;
                    ptr = strstr(ptr + 1, HTTP_STRINGS[HTTP_STR_CONTENT_LENGTH]);
                    if (ptr != 0)
                    {
                        char* value = ptr + 16;
                        ptr = strstr(ptr, "\r\n");
                        if (ptr != 0)
                        {
                            *ptr = 0;
                        }
                        contentLength = atoi(value);
                    } else {
                        contentLength = 0;
                    }

                    // Capture the content
                    size_t size = (&(httpPacketBuffer[httpPacketBufferIndex]) - content);
                    switch (httpAction)
                    {
                        case HTTP_ACTION_PUT :
                            httpPerformPut(contentLength, content, size);
                            break;
                        default :
                            httpPerformAction(contentLength, content, size);
                            break;
                    }
                }
            }
        }
    }
}

bool httpReadByte(uint8_t* value, uint32_t timeout = 3000)
{
    bool result = false;
    uint32_t start = millis();
    while (!result && ((millis() - start) < timeout))
    {
        if (Serial8.available())
        {
            *value = Serial8.read();
            result = true;
#ifdef HDMI_CDC_OUTPUT
        } else {
            hdmiSubLoop();
#endif
        }
    }
    return result;
}

size_t httpReceiveData(uint8_t connectionId, uint8_t* data, size_t size)
{
    size_t received = 0;
    if ((connectionId < HTTP_MAX_CONNECTIONS) && (size > 0))
    {
        if (size > MAX_RX_PACKET_SIZE)
        {
            size = MAX_RX_PACKET_SIZE;
        }

        http_connection_t* connection = &httpConnections[connectionId];
        uint32_t pendingGeneration = connection->pendingGeneration;
        Serial8.print(HTTP_STRINGS[HTTP_STR_AT_RECEIVE]);
        Serial8.print(connectionId);
        Serial8.print(',');
        Serial8.println(size);
        if (httpWaitFor("+CIPRECVDATA"))
        {
            // ESP-AT returns +CIPRECVDATA:<length>,<data>, while older
            // NonOS AT firmware returns +CIPRECVDATA,<length>:<data>.
            // Consume exactly <length> binary bytes for either format before
            // parsing the trailing response.
            uint8_t lengthSeparator;
            if (httpReadByte(&lengthSeparator) &&
                ((lengthSeparator == ':') || (lengthSeparator == ',')))
            {
                uint8_t dataSeparator = (lengthSeparator == ':') ? ',' : ':';
                size_t actualLength = 0;
                uint8_t value = 0;
                bool hasLength = false;
                bool validLength = true;
                while (validLength && httpReadByte(&value) &&
                    (value != dataSeparator))
                {
                    if ((value < '0') || (value > '9'))
                    {
                        validLength = false;
                    } else {
                        hasLength = true;
                        actualLength = (actualLength * 10) + (value - '0');
                        if (actualLength > size)
                        {
                            validLength = false;
                        }
                    }
                }
                if (validLength && hasLength && (value == dataSeparator))
                {
                    uint32_t start = millis();
                    while ((received < actualLength) &&
                        ((millis() - start) < HTTP_REQUEST_TIMEOUT_MS))
                    {
                        size_t count = Serial8.available();
                        if (count > (actualLength - received))
                        {
                            count = actualLength - received;
                        }
                        if (count > 0)
                        {
                            // Consume only buffered payload, leaving AT replies
                            // for the response parser after the transfer.
                            for (size_t i = 0; i < count; ++i)
                            {
                                data[received++] = Serial8.read();
                            }
                            start = millis();
                        }
#ifdef HDMI_CDC_OUTPUT
                        hdmiSubLoop();
#endif
                    }
                    if ((received == actualLength) &&
                        httpWaitFor(HTTP_STRINGS[HTTP_STR_AT_OK]))
                    {
                        // A fresh +IPD notification may have arrived while
                        // waiting for OK. Its length supersedes the value from
                        // before this read and must not be decremented again.
                        if (connection->pendingGeneration == pendingGeneration)
                        {
                            if (received < connection->pendingBytes)
                            {
                                connection->pendingBytes -= received;
                            } else {
                                connection->pendingBytes = 0;
                            }
                        }
                        connection->lastProgress = millis();
                    } else {
                        received = 0;
                    }
                }
            }
        }
    }
    return received;
}

bool httpRefreshPendingBytes(uint8_t connectionId)
{
    bool refreshed = false;
    if (connectionId < HTTP_MAX_CONNECTIONS)
    {
        Serial8.println(HTTP_STRINGS[HTTP_STR_AT_RECEIVE_LENGTH]);
        if (httpWaitFor(HTTP_STRINGS[HTTP_STR_AT_RECEIVE_LENGTH_REPLY]))
        {
            uint8_t currentConnection = 0;
            size_t length = 0;
            bool hasLength = false;
            bool complete = false;
            uint8_t value;
            while (!complete && httpReadByte(&value))
            {
                if ((value >= '0') && (value <= '9'))
                {
                    hasLength = true;
                    length = (length * 10) + (value - '0');
                } else if ((value == ',') || (value == '\r') ||
                    (value == '\n'))
                {
                    if (currentConnection == connectionId)
                    {
                        httpConnections[connectionId].pendingBytes =
                            hasLength ? length : 0;
                        refreshed = true;
                    }
                    if (value == ',')
                    {
                        ++currentConnection;
                        length = 0;
                        hasLength = false;
                    } else {
                        complete = true;
                    }
                } else {
                    complete = true;
                }
            }
            httpWaitFor(HTTP_STRINGS[HTTP_STR_AT_OK]);
        }
        if (!refreshed)
        {
            httpConnections[connectionId].pendingBytes = 0;
        }
    }
    return refreshed;
}

void httpResetRequest()
{
    httpTree.close();
    httpCopyFile.close();
    httpJobPhase = HTTP_JOB_IDLE;
    httpTxPhase = HTTP_TX_IDLE;
    httpTxFailed = false;
    if (httpUploadFile)
    {
        httpUploadFile.close();
    }
    httpAction = HTTP_ACTION_UNKNOWN;
    httpRequestFinished = false;
    httpConnectionClosed = false;
    httpPacketBufferIndex = 0;
    httpUploadBytesWritten = 0;
    httpUploadContentLength = 0;
    httpUploadCreated = false;
    httpResponseLength = 0;
    httpResponseOverflow = false;
    httpURLPath[0] = 0;
}

void httpFinishActiveRequest()
{
    int8_t connectionId = httpActiveConnection;
    if ((connectionId >= 0) &&
        (httpConnections[connectionId].generation == httpActiveGeneration))
    {
        if (httpConnectionClosed)
        {
            httpResetConnection(connectionId);
        } else {
            httpConnections[connectionId].closing = true;
            httpConnections[connectionId].closeStarted = millis();
        }
    }
    httpActiveConnection = -1;
    httpResetRequest();
}

void httpServiceClosingConnections()
{
    for (uint8_t connectionId = 0;
        connectionId < HTTP_MAX_CONNECTIONS; ++connectionId)
    {
        http_connection_t* connection = &httpConnections[connectionId];
        if (connection->closing)
        {
            uint32_t generation = connection->generation;
            if (connection->pendingBytes > 0)
            {
                size_t size = connection->pendingBytes;
                if (size > sizeof(httpDiscardBuffer))
                {
                    size = sizeof(httpDiscardBuffer);
                }
                httpReceiveData(connectionId, httpDiscardBuffer, size);
            }
            if (connection->closing &&
                ((millis() - connection->closeStarted) >=
                    HTTP_CLOSE_GRACE_MS))
            {
                Serial8.print(HTTP_STRINGS[HTTP_STR_AT_CLOSE]);
                Serial8.println(connectionId);
                httpWaitFor(HTTP_STRINGS[HTTP_STR_AT_OK]);
                if (connection->generation == generation)
                {
                    httpResetConnection(connectionId);
                }
            }
        }
    }
}

void httpSelectConnection()
{
    if (httpActiveConnection < 0)
    {
        for (uint8_t offset = 0;
            (offset < HTTP_MAX_CONNECTIONS) && (httpActiveConnection < 0);
            ++offset)
        {
            uint8_t connectionId = (httpNextConnection + offset) %
                HTTP_MAX_CONNECTIONS;
            if (!httpConnections[connectionId].closing &&
                (httpConnections[connectionId].pendingBytes > 0))
            {
                httpActiveConnection = connectionId;
                httpActiveGeneration = httpConnections[connectionId].generation;
                // Waiting behind another transfer must not consume this timeout.
                httpConnections[connectionId].lastProgress = millis();
                httpNextConnection = (connectionId + 1) % HTTP_MAX_CONNECTIONS;
                httpResetRequest();
            }
        }
    }
}

void httpOnTick()
{
    if (httpEnabled)
    {
        // Passive receive mode only reports connection events and the number
        // of bytes buffered by the ESP. Socket payload is pulled below for one
        // connection at a time.
        httpDrainAtInput();
        if (httpJobPhase != HTTP_JOB_IDLE)
        {
            if (httpConnectionClosed)
            {
                httpAbortJob();
            }
            httpServiceJob();
            if (httpActiveConnection >= 0)
            {
                // Local filesystem work is progress even without socket input.
                if (httpConnections[httpActiveConnection].generation == httpActiveGeneration)
                {
                    httpConnections[httpActiveConnection].lastProgress = millis();
                }
                if ((httpJobPhase == HTTP_JOB_IDLE) && httpRequestFinished)
                {
                    httpFinishActiveRequest();
                }
            }
        } else {
            httpServiceClosingConnections();
            httpSelectConnection();
            if (httpActiveConnection >= 0)
            {
                http_connection_t* connection =
                    &httpConnections[httpActiveConnection];
                if (httpConnectionClosed ||
                    ((millis() - connection->lastProgress) >=
                        HTTP_REQUEST_TIMEOUT_MS))
                {
                    httpFinishActiveRequest();
                } else if (connection->pendingBytes > 0)
                {
                    size_t capacity;
                    uint8_t* destination;
                    if (httpAction == HTTP_ACTION_UNKNOWN)
                    {
                        capacity = PACKET_BUFFER_SIZE - httpPacketBufferIndex;
                        destination = httpPacketBuffer + httpPacketBufferIndex;
                    } else {
                        capacity = PACKET_BUFFER_SIZE;
                        destination = httpPacketBuffer;
                    }
                    size_t requested = connection->pendingBytes;
                    if (requested > capacity)
                    {
                        requested = capacity;
                    }
                    size_t received = httpReceiveData(httpActiveConnection,
                        destination, requested);
                    if (received == 0)
                    {
                        // A passive +IPD length is a snapshot and can be stale by
                        // the time the data command is handled. Resynchronise the
                        // buffered length instead of aborting an active upload.
                        httpRefreshPendingBytes(httpActiveConnection);
                        if (httpConnectionClosed)
                        {
                            httpFinishActiveRequest();
                        }
                    } else {
                        if (httpAction == HTTP_ACTION_UNKNOWN)
                        {
                            httpPacketBufferIndex += received;
                            uint8_t* headerEnd = (uint8_t*)strnstr(
                                (const char*)httpPacketBuffer, "\r\n\r\n",
                                httpPacketBufferIndex);
                            if (headerEnd != 0)
                            {
                                httpProcessPacket();
                                httpPacketBufferIndex = 0;
                            } else if (httpPacketBufferIndex >= PACKET_BUFFER_SIZE)
                            {
                                httpSendHeader(HTTP_STRINGS[HTTP_STR_HTTP_413],
                                    HTTP_STRINGS[HTTP_STR_TEXT_PLAIN], 0);
                                httpFinishConnection();
                            }
                        } else {
                            httpPacketBufferIndex = received;
                            httpProcessPacket();
                            httpPacketBufferIndex = 0;
                        }
                        if ((httpJobPhase == HTTP_JOB_IDLE) &&
                            (httpRequestFinished || httpConnectionClosed))
                        {
                            httpFinishActiveRequest();
                        }
                    }
                }
            }
        }
        httpRefreshLiveStatus();
    }
}

void httpStartServer()
{
    httpStopServer();
    if (!httpEnabled)
    {
        // Wait for WiFi NTP to complete
        if (wifiNtpEnabled)
        {
            strcpy(httpServerStatus, HTTP_STRINGS[HTTP_STR_WAIT_NTP]);
            return;
        }

        // Close the UART, and open the port exclusively
        espUart.end(false);

        // Open the UART, and start the server
        Serial8.begin(115200);
        Serial8.println(HTTP_STRINGS[HTTP_STR_AT_ECHO_OFF]);
        httpWaitFor(HTTP_STRINGS[HTTP_STR_AT_OK]);
        Serial8.println(HTTP_STRINGS[HTTP_STR_AT_IP]);
        if (httpWaitFor(HTTP_STRINGS[HTTP_STR_AT_IP_REPLY]))
        {
            char ipAddress[MAX_PATH];
            size_t length = 0;
            uint8_t value;
            while ((length < (MAX_PATH - 1)) &&
                httpReadByte(&value, Serial8.getTimeout()) && (value != '\"'))
            {
                ipAddress[length++] = value;
            }
            ipAddress[length] = 0;
            if (strncmp(HTTP_STRINGS[HTTP_STR_NO_IP], ipAddress, 7) != 0)
            {
                // WiFi has an IP address
                if (snprintf(httpServerStatus, (MENU_STR_LEN + 1), "%s%s",
                    HTTP_STRINGS[HTTP_STR_ADDRESS], ipAddress) >=
                        (MENU_STR_LEN + 1))
                {
                    httpServerStatus[MENU_STR_LEN] = 0;
                }
                httpWaitFor(HTTP_STRINGS[HTTP_STR_AT_OK]);

                // Configure the server
                // Accept multiple connections
                bool configured;
                Serial8.println(HTTP_STRINGS[HTTP_STR_AT_MUX]);
                configured = httpWaitFor(HTTP_STRINGS[HTTP_STR_AT_OK]);
                if (configured)
                {
                    // Accept up to 5 connections (the ESP8266 maximum)
                    Serial8.print(HTTP_STRINGS[HTTP_STR_AT_SERVER_MAX]);
                    Serial8.println(HTTP_MAX_CONNECTIONS);
                    configured = httpWaitFor(HTTP_STRINGS[HTTP_STR_AT_OK]);
                }
                if (configured)
                {
                    // Set passive receive mode
                    Serial8.println(HTTP_STRINGS[HTTP_STR_AT_RECEIVE_MODE]);
                    configured = httpWaitFor(HTTP_STRINGS[HTTP_STR_AT_OK]);
                }
                if (configured)
                {
                    // Start the server on port 80
                    Serial8.println(HTTP_STRINGS[HTTP_STR_AT_SERVER_START]);
                    configured = httpWaitFor(HTTP_STRINGS[HTTP_STR_AT_OK]);
                }
                if (configured)
                {
                    // Set the TCP timeout
                    Serial8.println(HTTP_STRINGS[HTTP_STR_AT_TIMEOUT]);
                    configured = httpWaitFor(HTTP_STRINGS[HTTP_STR_AT_OK]);
                }

                // Configuration finished
                if (configured)
                {
                    for (uint8_t i = 0; i < HTTP_MAX_CONNECTIONS; ++i)
                    {
                        httpResetConnection(i);
                    }
                    httpActiveConnection = -1;
                    httpNextConnection = 0;
                    httpResetRequest();
                    httpEnabled = true;
                } else {
                    strcpy(httpServerStatus, HTTP_STRINGS[HTTP_STR_SERVER_ERR]);
                }
            } else {
                strcpy(httpServerStatus, HTTP_STRINGS[HTTP_STR_WAIT_IP]);
            }
        } else {
            strcpy(httpServerStatus, HTTP_STRINGS[HTTP_STR_WAIT_WIFI]);
        }
        if (!httpEnabled)
        {
            Serial8.end();
        }
    }
}

void httpStopServer()
{
    // Finish cancellation before callers can reuse the menu scratch storage.
    // NOTE: The menu ROM waits for its redraw acknowledgement during Stop.
    httpAbortJob();
    while ((httpJobPhase != HTTP_JOB_IDLE) || (httpTxPhase != HTTP_TX_IDLE))
    {
        httpDrainAtInput();
        if (httpJobPhase != HTTP_JOB_IDLE)
        {
            httpServiceJob();
        } else {
            // Finish an in-flight ESP payload before sending another command.
            httpServiceSend();
#ifdef HDMI_CDC_OUTPUT
            hdmiSubLoop();
#endif
        }
    }
    httpTree.close();
    httpCopyFile.close();
    httpJobPhase = HTTP_JOB_IDLE;
    if (httpEnabled)
    {
        Serial8.println(HTTP_STRINGS[HTTP_STR_AT_SERVER_STOP]);
        httpWaitFor(HTTP_STRINGS[HTTP_STR_AT_OK]);
        Serial8.end();
    }

    // Close any partial upload even if the server has already transitioned
    // out of its enabled state.
    if (httpUploadFile)
    {
        httpUploadFile.close();
    }
    httpServerStatus[0] = 0;
    httpEnabled = false;
    httpJobAction = HTTP_ACTION_UNKNOWN;
    httpOperationStatus[0] = 0;
    httpOperationPath[0] = 0;
    httpProgressDirty = false;
    httpTxFailed = false;
    httpAction = HTTP_ACTION_UNKNOWN;
    httpPutBytesTransferred = 0;
    httpGetBytesTransferred = 0;
    httpActiveConnection = -1;
    httpNextConnection = 0;
    httpAtLineIndex = 0;
    httpResetRequest();
    for (uint8_t i = 0; i < HTTP_MAX_CONNECTIONS; ++i)
    {
        httpResetConnection(i);
    }
}
