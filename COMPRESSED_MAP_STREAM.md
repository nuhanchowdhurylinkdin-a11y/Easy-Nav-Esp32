# Compressed map image stream

The phone renders the visible map viewport at 240 × 280 pixels, JPEG-encodes
it, rotates the crop around the car into heading-up orientation, and streams it
to the ESP32 over the existing TCP connection. This keeps the OSM roads, route,
traveled section, destination, and vehicle marker from the phone's rendered map.

## TCP protocol

Each line ends with `\n`. The ESP32 announces image protocol version 2 with
`HELLO,2` after connecting.

```text
I,<frame-id>,<jpeg-byte-count>
J,<frame-id>,<base64-chunk>
J,<frame-id>,<base64-chunk>
...
F,<frame-id>
```

The phone sends base64 chunks of at most 300 characters. JPEG frames are
limited to 28 KiB. The ESP32 accepts a frame only when its ID, byte count,
JPEG signature, and 240 × 280 dimensions are valid. It replies `OK F,<id>`
only after decoding and drawing. The phone keeps at most one frame in flight;
while the ESP32 is busy, position changes coalesce into one fresh capture so
TCP cannot build a stale-frame backlog. `X` clears the previous frame when
the route is removed. The existing vector protocol remains available for
version 1 clients.

## WROOM-32 memory budget

The standard ESP32-WROOM-32 has 520 KiB of on-chip SRAM and does not provide
PSRAM. A 240 × 280 RGB565 frame uses 134,400 bytes. The JPEG input buffer is
28,672 bytes; JPEGDEC documents less than 22 KiB of working memory. The old
8-bit vector canvas (67,200 bytes) is released when the first JPEG frame is
received, so it is replaced by the RGB565 frame buffer rather than kept next
to it. If the contiguous RGB565 allocation fails, JPEGDEC falls back to drawing
decoded blocks directly to TFT GRAM instead of rejecting the frame.

The app keeps JPEG quality between 48 and 72, using 4:4:4 chroma so small map
labels and colored route edges retain detail. Frames are rate-limited to at
most 10 per second; position updates request fresh frames without queueing
stale frames.
