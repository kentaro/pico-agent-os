MEMORY {
    BOOT2  : ORIGIN = 0x10000000, LENGTH = 0x100
    FLASH  : ORIGIN = 0x10000100, LENGTH = 2048K - 0x100 - 64K
    KV     : ORIGIN = 0x101F0000, LENGTH = 64K
    RAM    : ORIGIN = 0x20000000, LENGTH = 256K
}

SECTIONS {
    .boot2 ORIGIN(BOOT2) :
    {
        KEEP(*(.boot2));
    } > BOOT2
} INSERT BEFORE .text;

_kv_region_start = ORIGIN(KV);
_kv_region_end   = ORIGIN(KV) + LENGTH(KV);
