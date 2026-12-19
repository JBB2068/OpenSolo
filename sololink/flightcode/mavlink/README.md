# sololink MAVLink library

`c_library/` is generated MAVLink2 C code (it also parses MAVLink1). Do not edit it by hand.

Generated with:

- definitions: https://github.com/ArduPilot/mavlink, commit `ed44169bcecef9e31156789516c56624015c3443` (2026-12-01),
  `message_definitions/v1.0/ardupilotmega.xml`
- generator: pymavlink 2.4.50, `python -m pymavlink.tools.mavgen --lang=C --wire-protocol=2.0 --output=c_library ardupilotmega.xml`

Before this, sololink used a MAVLink1-only library generated in January 2016. CRC_EXTRA and base lengths match
the old library for every message sololink uses. The only differences are messages sololink does not use
(the three `*_COV` messages, `LANDING_TARGET`, and the 3DR-only `GPS_ACCURACY` at id 225, which upstream now
uses for `EFI_STATUS`).

Include the dialect as `c_library/ardupilotmega/mavlink.h` (not `common/`), so the CRC table covers the whole
dialect.

`mavlink_frame.h` has helpers for code that walks raw frames (either version) and the MAVLink1-first output
policy. `test/` has a host test: `make -C test`.
