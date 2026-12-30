# MAVLink C headers (subset)

Unmodified files from <https://github.com/mavlink/c_library_v2>, commit
`17d42c31e8ca30a9e6dd85a8393953878f414bf3` (2026-12-27): the protocol headers and the five messages that
`tools/px4_bridge` uses. They are the output of the MAVLink generator, which is MIT licensed for generated C code.

Only `tools/px4_bridge/src/MavlinkHil.h` includes them (ADR-0008). `SHA256SUMS` lists the files; check them with
`sha256sum -c SHA256SUMS`. To update, copy the same files from a newer commit and change the commit above.
