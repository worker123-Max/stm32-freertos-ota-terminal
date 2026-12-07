/* =====================================================================
 * crc32.c —— Bootloader 侧的 CRC32
 * ---------------------------------------------------------------------
 * 算法和 App 里 ota.c 的那份**必须完全一致**，否则 App 算出来能过、
 * Bootloader 一算就报错，固件永远装不进去。
 *
 * 多项式 0xEDB88320（CRC-32/ISO-HDLC，和 zlib 的 crc32 一样）。
 * 不用查表：48KB 算一遍约 27ms，只在开机拷之前算一次，不值得为它
 * 占 1KB Flash —— Bootloader 总共才 16KB，能省则省。
 * ===================================================================== */

#include "boot.h"

uint32_t Crc_Begin(void)
{
    return 0xFFFFFFFFUL;
}

uint32_t Crc_Feed(uint32_t c, const uint8_t *p, uint32_t n)
{
    uint8_t i;
    while (n--) {
        c ^= *p++;
        for (i = 0; i < 8; i++) {
            if (c & 1U) c = (c >> 1) ^ 0xEDB88320UL;
            else        c = (c >> 1);
        }
    }
    return c;
}

uint32_t Crc_End(uint32_t c)
{
    return c ^ 0xFFFFFFFFUL;
}
