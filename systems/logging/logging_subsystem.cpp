#include <Arduino.h>
#include <string.h>
#include "SdFat.h"
#include "ring_buffer.h"
#include "logging_subsystem.h"

#define BUFFER_SIZE 4096 // power of two; 128 is too small for ~100 Hz sensors
#define MAX_PAYLOAD 64
#define HEADER_SIZE 10 // START(2), sys, sub, level, ts(4), len
// packet = HEADER + payload + END(2)

static_assert((BUFFER_SIZE & (BUFFER_SIZE - 1)) == 0, "BUFFER_SIZE must be power of two");

// move to main at some point
static SdFat sd;
static FsFile myFile;
static ringbuf_t buffer;
static uint8_t backing_buffer[BUFFER_SIZE];
static RingBuffer logging_buffer;

static volatile uint32_t packet_drop = 0;
static uint32_t bytes_lost = 0; // popped from the buffer but not written to SD

bool initialize_sd()
{
    if (!sd.begin(SdioConfig(FIFO_SDIO)))
    {
        Serial.println("[ERROR] SD initialization failed!");
        return false;
    }
    if (!logging_buffer.ringbuf_init(&buffer, backing_buffer, BUFFER_SIZE))
    {
        Serial.println("[ERROR] Buffer initialization failed!");
        return false;
    }
    packet_drop = 0; // fresh buffer, fresh drop and loss counts
    bytes_lost = 0;
    // One file per boot: datalog_0000.bin, datalog_0001.bin, ... O_EXCL never reuses an existing log.
    // risk: boot does one exists() per old log, slow past ~1000 files; clear the card before then.
    char filename[20];
    unsigned id = 0;
    do
        snprintf(filename, sizeof(filename), "datalog_%04u.bin", id);
    while (sd.exists(filename) && ++id < 10000);
    if (id >= 10000 || !myFile.open(filename, O_WRONLY | O_CREAT | O_EXCL))
    {
        Serial.println("[ERROR] Could not create log file.");
        return false;
    }
    Serial.printf("[SUCCESS] Logging to %s\n", filename);
    return true;
}

bool write_to_sd(bool force)
{
    if (!myFile.isOpen())
        return false;

    static uint32_t last_sync = 0;
    uint8_t chunk[512];
    bool ok = true;

    // write full sectors; on force, also write the partial remainder
    while (logging_buffer.ringbuf_count(&buffer) >= sizeof(chunk) ||
           (force && !logging_buffer.ringbuf_is_empty(&buffer)))
    {
        size_t n = 0;
        while (n < sizeof(chunk) && logging_buffer.ringbuf_pop(&buffer, &chunk[n]))
            n++;
        size_t written = myFile.write(chunk, n);
        if (written != n)
        {
            // The chunk has already left the ring buffer, so it is dropped;
            // count it so the loss shows up in logging_lost_bytes().
            bytes_lost += (written < n) ? (uint32_t)(n - written) : (uint32_t)n;
            Serial.println("[ERROR] SD write failed.");
            ok = false;
            break;
        }
    }

    if (force || millis() - last_sync >= 1000)
    {
        myFile.sync();
        last_sync = millis();
    }
    return ok;
}

void logging_close()
{
    write_to_sd(true);
    myFile.close();
}

uint32_t logging_dropped() { return packet_drop; }

uint32_t logging_lost_bytes() { return bytes_lost; }

// Whole packet is pushed or none is
static bool write_to_buffer(const uint8_t *data, size_t len)
{
    if (!data || len == 0)
        return false;
    if (len > logging_buffer.ring_buf_remaining(&buffer))
    {
        packet_drop++;
        return false;
    }
    for (size_t i = 0; i < len; ++i)
        logging_buffer.ringbuf_push(&buffer, data[i]);
    return true;
}

bool log_message(uint8_t system_code, uint8_t subsystem_code, uint8_t level,
                 const void *payload, uint8_t payload_len)
{
    if (payload_len > MAX_PAYLOAD || (payload_len && !payload))
        return false;

    uint8_t msg[HEADER_SIZE + MAX_PAYLOAD + 2];
    size_t i = 0;

    put_be16(&msg[i], MESSAGE_START);
    i += 2;
    msg[i++] = system_code;
    msg[i++] = subsystem_code;
    msg[i++] = level;
    put_be32(&msg[i], millis());
    i += 4;
    msg[i++] = payload_len;
    if (payload_len)
    {
        memcpy(&msg[i], payload, payload_len);
        i += payload_len;
    }
    put_be16(&msg[i], END_MESSAGE);
    i += 2;

    return write_to_buffer(msg, i);
}
