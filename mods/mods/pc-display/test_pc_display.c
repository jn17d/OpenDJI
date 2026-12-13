/* Host test for the pc-display AU parser. */
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <assert.h>

int pc_display_parse(const uint8_t *buf, size_t len, size_t *off,
                     const uint8_t **au, size_t *au_len);

static void put32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xff);
    p[1] = (uint8_t)((v >> 8) & 0xff);
    p[2] = (uint8_t)((v >> 16) & 0xff);
    p[3] = (uint8_t)((v >> 24) & 0xff);
}

int main(void)
{
    uint8_t buf[64];
    size_t off = 0, alen = 0;
    const uint8_t *au = NULL;

    memset(buf, 0, sizeof buf);
    put32(buf, 2);
    buf[4] = 0xAA; buf[5] = 0xBB;
    put32(buf + 6, 3);
    buf[10] = 0x00; buf[11] = 0x00; buf[12] = 0x01;

    assert(pc_display_parse(buf, 13, &off, &au, &alen) == 1);
    assert(alen == 2 && au == buf + 4 && off == 6);
    assert(pc_display_parse(buf, 13, &off, &au, &alen) == 1);
    assert(alen == 3 && au == buf + 10 && off == 13);
    assert(pc_display_parse(buf, 13, &off, &au, &alen) == 0);

    /* partial prefix */
    off = 0;
    assert(pc_display_parse(buf, 3, &off, &au, &alen) == 0);
    /* partial AU */
    put32(buf, 5);
    buf[4] = 1; buf[5] = 2; buf[6] = 3;
    off = 0;
    assert(pc_display_parse(buf, 7, &off, &au, &alen) == 0);
    /* invalid lengths */
    put32(buf, 0xFFFFFFFFu);
    off = 0;
    assert(pc_display_parse(buf, 8, &off, &au, &alen) == -1);
    put32(buf, 0);
    off = 0;
    assert(pc_display_parse(buf, 4, &off, &au, &alen) == -1);
    /* OSD control frame */
    put32(buf, 0xB4700004u);
    buf[4] = 85; buf[5] = 2; buf[6] = 0x3A; buf[7] = 0x1E;
    off = 0;
    assert(pc_display_parse(buf, 7, &off, &au, &alen) == 0);
    assert(pc_display_parse(buf, 8, &off, &au, &alen) == 2);
    assert(alen == 4 && au == buf + 4 && au[0] == 85 && off == 8);

    printf("test_pc_display: OK\n");
    return 0;
}
