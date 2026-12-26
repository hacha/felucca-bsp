/* SPDX-License-Identifier: MPL-2.0
 * Copyright (C) 2026 Kerem Kilic (Ellic Studio) */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
static uint32_t spi[5], pc_out, pc_in, pc_dir, pc_die, pa_out, pa_dir, map;
/* a panel on the pins: takes the command on the clock's rise, answers RDSCL on its fall (a dummy bit, then 16) with the
 * row it was at when the command before came, as the FM-1's does; a row goes by with every command */
static struct { uint32_t was, bits, cmd, answer, row, latched, commands; } panel;
static void panel_look(void)
{
    uint32_t now = pc_out, rise = ~panel.was & now & 1u << 9, fall = panel.was & ~now & 1u << 9;
    panel.was = now;
    if (now & 1u << 7) {
        panel.bits = panel.cmd = 0;
        return;
    }
    if (rise && panel.bits++ < 8u) {
        panel.cmd = panel.cmd << 1 | (now >> 10 & 1u);
        if (panel.bits == 8u) {
            assert(panel.cmd == 0x45u && !(now & 1u << 8));
            panel.answer = panel.latched;
            panel.latched = panel.row += 37u;
            panel.commands++;
        }
    }
    if (fall && panel.bits >= 8u) {
        assert(pc_dir & 1u << 10);             /* nobody else drives the wire */
        pc_in = panel.bits >= 9u && panel.bits < 25u && panel.answer >> (24u - panel.bits) & 1u ? 1u << 10 : 0;
    }
}
static uint32_t *reg(uint32_t addr)
{
    panel_look();
    switch (addr) {
    case 0x50084u: return &pc_in;
    case 0x5008Cu: return &pc_die;
    case 0x50080u: return &pc_out;
    case 0x50088u: return &pc_dir;
    case 0x50000u: return &pa_out;
    case 0x50008u: return &pa_dir;
    case 0x51020u: return &map;
    default: assert(addr >= 0x11D00u && addr <= 0x11D10u); return &spi[(addr - 0x11D00u) / 4u];
    }
}
#define FM1_LCD_REG(addr) (*reg(addr))
#include "fm1_lcd_hw.h"
int main(void)
{
    static uint8_t pixels[480];
    pc_out = pc_dir = pa_out = pa_dir = 0xFFFFFFFFu;
    fm1_lcd_hw_init();
    assert(spi[0] == 0x4021 && spi[1] == 4);
    assert(pc_out & FM1_LCD_CS);
    assert(!(pc_dir & (FM1_LCD_CS | FM1_LCD_DC | FM1_LCD_CLK | FM1_LCD_DO)));
    assert(!(pa_out & FM1_LCD_BL) && !(pa_dir & FM1_LCD_BL));
    fm1_lcd_send_cmd(0x2C);
    assert(!(pc_out & (FM1_LCD_CS | FM1_LCD_DC)) && spi[2] == 0x2C);
    spi[0] |= 0x8000u;
    assert(fm1_lcd_wait() == 0 && fm1_lcd_timeouts == 0);
    fm1_lcd_deselect();
    assert(pc_out & FM1_LCD_CS);
    fm1_lcd_send_data(pixels, sizeof pixels);
    assert(!(pc_out & FM1_LCD_CS) && (pc_out & FM1_LCD_DC));
    assert(spi[3] == (uint32_t)(uintptr_t)pixels && spi[4] == sizeof pixels);
    spi[0] &= ~0x8000u;
    spi[0] |= 1u;
    assert(fm1_lcd_wait() == -1 && fm1_lcd_timeouts == 1 && (spi[0] & 1u)); /* counted; SPI stays on */
    assert(spi[0] & 0x4000u); /* pending cleared either way */
    fm1_lcd_deselect();
    assert(pc_out & FM1_LCD_CS);
    spi[0] |= 0x8000u;
    assert(fm1_lcd_wait() == 0 && fm1_lcd_timeouts == 1); /* a caller that inits once keeps drawing */
    fm1_lcd_spi_off();
    assert(!(spi[0] & 1u));
    fm1_lcd_hw_init();
    assert(spi[0] & 1u); /* reinit recovers the disabled controller */
    panel.row = panel.latched = 100;
    for (uint32_t k = 0; k < 6u; k++) {      /* the row of the look's own first command, not the one before it */
        uint32_t before = panel.row, got = fm1_lcd_scanline();
        assert(got == before + 37u && panel.commands == 2u * k + 2u);
        assert((pc_out & FM1_LCD_CS) && !(pc_dir & FM1_LCD_DO) && (spi[0] & 1u) && !(pc_out & FM1_LCD_CLK));
    }
    fm1_lcd_backlight(0);
    assert(pa_out & FM1_LCD_BL);
    fm1_lcd_backlight(1);
    assert(!(pa_out & FM1_LCD_BL));
    puts("LCD transport: pins, DMA address/count, timeout, SPI off, recovery and scanline checks passed");
    return 0;
}
