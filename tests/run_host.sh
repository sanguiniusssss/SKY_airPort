#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
# Board-only declarations are provided by the host fixture.
for h in main rm_referee remote_control usart bsp_gpio; do
    printf '#include <stdint.h>\n#include <stddef.h>\n' > "$tmp/$h.h"
done
cc -std=c11 -Wall -Wextra -Werror -ffunction-sections -fdata-sections -Wl,--gc-sections \
   -I"$tmp" -Iapplication/airport -Iapplication/airport_cmd -Ibsp/usart \
   -Imodules/airport_dispatch -Imodules/aircraft_comm -Imodules/pad_switch \
   -Imodules/message_center -Imodules/master_machine -Imodules/algorithm \
   tests/airport_host.c modules/master_machine/seasky_protocol.c \
   modules/algorithm/crc8.c modules/algorithm/crc16.c -lm -o "$tmp/test"
"$tmp/test"
