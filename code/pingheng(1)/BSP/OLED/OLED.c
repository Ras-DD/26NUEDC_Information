#include "oled.h"
#include "board.h"
#include "stdio.h"
#define OLED_ADDRESS 0x3C

#define OLED_PAGE 8
#define OLED_ROW  (8 * OLED_PAGE)
#define OLED_COLUMN 128
#define OLED_I2C_TIMEOUT 1000000U
#define OLED_TX_BUFFER_LEN (1U + OLED_COLUMN)

uint8_t OLED_GRAM[OLED_PAGE][OLED_COLUMN];
volatile uint8_t OLED_I2C_LastError = 0;
static uint8_t sendBuffer[2];
static uint8_t oledAsyncGram[OLED_PAGE][OLED_COLUMN];
static uint8_t oledAsyncTxBuffer[OLED_TX_BUFFER_LEN];
static volatile uint16_t oledAsyncTxLen = 0;
static volatile uint16_t oledAsyncTxIndex = 0;
static volatile uint8_t oledAsyncBusy = 0;
static volatile uint8_t oledAsyncPage = 0;
static volatile uint8_t oledAsyncEndPage = 0;
static volatile uint8_t oledAsyncPhase = 0;
static volatile uint8_t oledAsyncNeedsNext = 0;

static void OLED_FormatSignedFloat1(char *buf, float value)
{
    int scaled;
    int integer;
    int decimal;

    if (value >= 0.0f) {
        scaled = (int)(value * 10.0f + 0.5f);
        buf[0] = '+';
    } else {
        scaled = (int)(-value * 10.0f + 0.5f);
        buf[0] = '-';
    }

    integer = scaled / 10;
    decimal = scaled % 10;
    sprintf(&buf[1], "%d.%d", integer, decimal);
}

void OLED_ShowBalance(float ball_position_cm, uint8_t valid, float target_cm, uint8_t task_id, uint8_t key2_pressed, uint8_t capture_armed)
{
    char pos_buf[12];
    char target_buf[12];
    char line[24];

    if (OLED_IsBusy()) {
        return;
    }

    OLED_FormatSignedFloat1(pos_buf, ball_position_cm);
    OLED_FormatSignedFloat1(target_buf, target_cm);
    OLED_NewFrame();

    if (capture_armed) {
        sprintf(line, "TASK:3");
    } else {
        sprintf(line, "TASK:%u", task_id);
    }
    OLED_PrintASCIIString(0, 0, line, &afont8x6, OLED_COLOR_NORMAL);

    if (task_id == 3) {
        if (valid) {
            sprintf(line, "P:%scm", pos_buf);
        } else {
            sprintf(line, "P:--.-cm");
        }
        OLED_PrintASCIIString(0, 16, line, &afont8x6, OLED_COLOR_NORMAL);

        sprintf(line, "TG:%scm", target_buf);
        OLED_PrintASCIIString(0, 32, line, &afont8x6, OLED_COLOR_NORMAL);

        sprintf(line, "KEY2:%u", key2_pressed ? 1 : 0);
        OLED_PrintASCIIString(0, 48, line, &afont8x6, OLED_COLOR_NORMAL);
    }

    OLED_ShowFramePages(0, 8);
}
static void OLED_AsyncStop(uint8_t error)
{
    DL_I2C_disableInterrupt(I2C_0_INST, DL_I2C_INTERRUPT_CONTROLLER_TXFIFO_TRIGGER);
    DL_I2C_resetControllerTransfer(I2C_0_INST);
    DL_I2C_flushControllerTXFIFO(I2C_0_INST);
    oledAsyncBusy = 0;
    oledAsyncTxLen = 0;
    oledAsyncTxIndex = 0;
    oledAsyncPhase = 0;
    oledAsyncNeedsNext = 0;
    OLED_I2C_LastError = error;
}

static uint8_t OLED_WaitIdle(void)
{
    uint32_t timeout = OLED_I2C_TIMEOUT;

    while (!(DL_I2C_getControllerStatus(I2C_0_INST) & DL_I2C_CONTROLLER_STATUS_IDLE)) {
        if (--timeout == 0) {
            OLED_I2C_LastError = 1;
            return 0;
        }
    }

    return 1;
}

static uint8_t OLED_WaitBusFree(void)
{
    uint32_t timeout = OLED_I2C_TIMEOUT;

    while (DL_I2C_getControllerStatus(I2C_0_INST) & DL_I2C_CONTROLLER_STATUS_BUSY_BUS) {
        if (--timeout == 0) {
            OLED_I2C_LastError = 2;
            return 0;
        }
    }

    return 1;
}

uint8_t OLED_Send(uint8_t *data, uint8_t len)
{
    const uint32_t doneMask = DL_I2C_INTERRUPT_CONTROLLER_TX_DONE |
                              DL_I2C_INTERRUPT_CONTROLLER_NACK |
                              DL_I2C_INTERRUPT_CONTROLLER_ARBITRATION_LOST;
    uint32_t timeout = OLED_I2C_TIMEOUT;

    if (!OLED_WaitIdle()) return 0;

    DL_I2C_clearInterruptStatus(I2C_0_INST, doneMask);
    DL_I2C_flushControllerTXFIFO(I2C_0_INST);

    if (DL_I2C_fillControllerTXFIFO(I2C_0_INST, data, len) != len) {
        OLED_I2C_LastError = 3;
        return 0;
    }

    DL_I2C_startControllerTransfer(I2C_0_INST, OLED_ADDRESS, DL_I2C_CONTROLLER_DIRECTION_TX, len);

    while (timeout > 0) {
        uint32_t status = DL_I2C_getControllerStatus(I2C_0_INST);
        uint32_t irq = DL_I2C_getRawInterruptStatus(I2C_0_INST, doneMask);
        timeout--;

        if (status & DL_I2C_CONTROLLER_STATUS_ERROR) {
            OLED_I2C_LastError = 4;
            break;
        }
        if (irq & DL_I2C_INTERRUPT_CONTROLLER_NACK) {
            OLED_I2C_LastError = 5;
            break;
        }
        if (irq & DL_I2C_INTERRUPT_CONTROLLER_ARBITRATION_LOST) {
            OLED_I2C_LastError = 6;
            break;
        }
        if (irq & DL_I2C_INTERRUPT_CONTROLLER_TX_DONE) {
            DL_I2C_clearInterruptStatus(I2C_0_INST, doneMask);
            if (!OLED_WaitBusFree()) return 0;
            OLED_I2C_LastError = 0;
            return 1;
        }
    }

    if (timeout == 0) OLED_I2C_LastError = 7;

    DL_I2C_clearInterruptStatus(I2C_0_INST, doneMask);
    DL_I2C_resetControllerTransfer(I2C_0_INST);
    DL_I2C_flushControllerTXFIFO(I2C_0_INST);
    OLED_WaitBusFree();
    return 0;
}

void OLED_SendCmd(uint8_t cmd)  { sendBuffer[0] = 0x00; sendBuffer[1] = cmd; OLED_Send(sendBuffer, 2); }
void OLED_SendData(uint8_t data) { sendBuffer[0] = 0x40; sendBuffer[1] = data; OLED_Send(sendBuffer, 2); }

static uint8_t OLED_AsyncStartTransfer(uint16_t len)
{
    const uint32_t doneMask = DL_I2C_INTERRUPT_CONTROLLER_TX_DONE |
                              DL_I2C_INTERRUPT_CONTROLLER_NACK |
                              DL_I2C_INTERRUPT_CONTROLLER_ARBITRATION_LOST |
                              DL_I2C_INTERRUPT_CONTROLLER_TXFIFO_TRIGGER;
    uint32_t status = DL_I2C_getControllerStatus(I2C_0_INST);

    if (!(status & DL_I2C_CONTROLLER_STATUS_IDLE) ||
        (status & DL_I2C_CONTROLLER_STATUS_BUSY_BUS)) {
        return 0;
    }

    DL_I2C_clearInterruptStatus(I2C_0_INST, doneMask);
    DL_I2C_flushControllerTXFIFO(I2C_0_INST);

    oledAsyncTxLen = len;
    oledAsyncTxIndex = DL_I2C_fillControllerTXFIFO(I2C_0_INST,
        oledAsyncTxBuffer, oledAsyncTxLen);

    if (oledAsyncTxIndex < oledAsyncTxLen) {
        DL_I2C_enableInterrupt(I2C_0_INST,
            DL_I2C_INTERRUPT_CONTROLLER_TXFIFO_TRIGGER);
    } else {
        DL_I2C_disableInterrupt(I2C_0_INST,
            DL_I2C_INTERRUPT_CONTROLLER_TXFIFO_TRIGGER);
    }

    DL_I2C_startControllerTransfer(I2C_0_INST, OLED_ADDRESS,
        DL_I2C_CONTROLLER_DIRECTION_TX, oledAsyncTxLen);

    return 1;
}

static uint8_t OLED_AsyncStartNext(void)
{
    if (oledAsyncPage >= oledAsyncEndPage) {
        oledAsyncBusy = 0;
        OLED_I2C_LastError = 0;
        return 1;
    }

    switch (oledAsyncPhase) {
        case 0:
            oledAsyncTxBuffer[0] = 0x00;
            oledAsyncTxBuffer[1] = 0xB0 + oledAsyncPage;
            oledAsyncPhase = 1;
            return OLED_AsyncStartTransfer(2);

        case 1:
            oledAsyncTxBuffer[0] = 0x00;
            oledAsyncTxBuffer[1] = 0x00;
            oledAsyncPhase = 2;
            return OLED_AsyncStartTransfer(2);

        case 2:
            oledAsyncTxBuffer[0] = 0x00;
            oledAsyncTxBuffer[1] = 0x10;
            oledAsyncPhase = 3;
            return OLED_AsyncStartTransfer(2);

        default:
            oledAsyncTxBuffer[0] = 0x40;
            memcpy(&oledAsyncTxBuffer[1], oledAsyncGram[oledAsyncPage], OLED_COLUMN);
            oledAsyncPage++;
            oledAsyncPhase = 0;
            return OLED_AsyncStartTransfer(1 + OLED_COLUMN);
    }
}

void OLED_EnableAsync(void)
{
    const uint32_t doneMask = DL_I2C_INTERRUPT_CONTROLLER_TX_DONE |
                              DL_I2C_INTERRUPT_CONTROLLER_NACK |
                              DL_I2C_INTERRUPT_CONTROLLER_ARBITRATION_LOST |
                              DL_I2C_INTERRUPT_CONTROLLER_TXFIFO_TRIGGER;

    DL_I2C_disableInterrupt(I2C_0_INST, DL_I2C_INTERRUPT_CONTROLLER_TXFIFO_TRIGGER);
    DL_I2C_clearInterruptStatus(I2C_0_INST, doneMask);
    oledAsyncBusy = 0;
    oledAsyncNeedsNext = 0;
    NVIC_EnableIRQ(I2C_0_INST_INT_IRQN);
}

void OLED_Task(void)
{
    uint32_t status;

    if (!oledAsyncBusy || !oledAsyncNeedsNext) return;

    status = DL_I2C_getControllerStatus(I2C_0_INST);
    if ((status & DL_I2C_CONTROLLER_STATUS_IDLE) &&
        !(status & DL_I2C_CONTROLLER_STATUS_BUSY_BUS)) {
        oledAsyncNeedsNext = 0;
        if (!OLED_AsyncStartNext()) {
            OLED_AsyncStop(8);
        }
    }
}

uint8_t OLED_IsBusy(void)
{
    OLED_Task();
    return oledAsyncBusy;
}

uint8_t OLED_ShowFramePages(uint8_t startPage, uint8_t pageCount)
{
    uint8_t endPage;

    OLED_Task();
    if (startPage >= OLED_PAGE || pageCount == 0) return 0;
    if (oledAsyncBusy) return 0;

    endPage = startPage + pageCount;
    if (endPage > OLED_PAGE) endPage = OLED_PAGE;

    for (uint8_t page = startPage; page < endPage; page++) {
        memcpy(oledAsyncGram[page], OLED_GRAM[page], OLED_COLUMN);
    }

    oledAsyncPage = startPage;
    oledAsyncEndPage = endPage;
    oledAsyncPhase = 0;
    oledAsyncBusy = 1;
    oledAsyncNeedsNext = 0;

    if (!OLED_AsyncStartNext()) {
        oledAsyncBusy = 0;
        OLED_I2C_LastError = 8;
        return 0;
    }

    return 1;
}

static uint8_t CMD_Data[] = {
    0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40, 0xA1, 0xC8, 0xDA,
    0x12, 0x81, 0xCF, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6, 0x8D, 0x14, 0xAF
};

void OLED_Init(void) {
    delay_ms(20);
    for (uint8_t i = 0; i < 23; i++) OLED_SendCmd(CMD_Data[i]);
    OLED_NewFrame();
    for (uint8_t page = 0; page < OLED_PAGE; page++) {
        OLED_SendCmd(0xB0 + page);
        OLED_SendCmd(0x00);
        OLED_SendCmd(0x10);
        for (uint8_t column = 0; column < OLED_COLUMN; column++) {
            OLED_SendData(0x00);
        }
    }
}

void OLED_DisPlay_On(void)  { OLED_SendCmd(0x8D); OLED_SendCmd(0x14); OLED_SendCmd(0xAF); }
void OLED_DisPlay_Off(void) { OLED_SendCmd(0x8D); OLED_SendCmd(0x10); OLED_SendCmd(0xAE); }
void OLED_SetColorMode(OLED_ColorMode m) { OLED_SendCmd(m == OLED_COLOR_NORMAL ? 0xA6 : 0xA7); }

void OLED_NewFrame(void) { memset(OLED_GRAM, 0, sizeof(OLED_GRAM)); }

void OLED_ShowFrame(void) {
    OLED_ShowFramePages(0, OLED_PAGE);
}

void I2C_0_INST_IRQHandler(void)
{
    switch (DL_I2C_getPendingInterrupt(I2C_0_INST)) {
        case DL_I2C_IIDX_CONTROLLER_TXFIFO_TRIGGER:
            if (!oledAsyncBusy) {
                DL_I2C_disableInterrupt(I2C_0_INST,
                    DL_I2C_INTERRUPT_CONTROLLER_TXFIFO_TRIGGER);
                break;
            }

            if (oledAsyncTxIndex < oledAsyncTxLen) {
                oledAsyncTxIndex += DL_I2C_fillControllerTXFIFO(I2C_0_INST,
                    &oledAsyncTxBuffer[oledAsyncTxIndex],
                    oledAsyncTxLen - oledAsyncTxIndex);
            }

            if (oledAsyncTxIndex >= oledAsyncTxLen) {
                DL_I2C_disableInterrupt(I2C_0_INST,
                    DL_I2C_INTERRUPT_CONTROLLER_TXFIFO_TRIGGER);
            }
            break;

        case DL_I2C_IIDX_CONTROLLER_TX_DONE:
            DL_I2C_disableInterrupt(I2C_0_INST,
                DL_I2C_INTERRUPT_CONTROLLER_TXFIFO_TRIGGER);
            if (oledAsyncBusy) oledAsyncNeedsNext = 1;
            break;

        case DL_I2C_IIDX_CONTROLLER_NACK:
            OLED_AsyncStop(5);
            break;

        case DL_I2C_IIDX_CONTROLLER_ARBITRATION_LOST:
            OLED_AsyncStop(6);
            break;

        default:
            break;
    }
}

void OLED_SetPixel(uint8_t x, uint8_t y, OLED_ColorMode c) {
    if (x >= OLED_COLUMN || y >= OLED_ROW) return;
    if (!c) OLED_GRAM[y / 8][x] |= 1 << (y % 8);
    else    OLED_GRAM[y / 8][x] &= ~(1 << (y % 8));
}

void OLED_SetByte_Fine(uint8_t page, uint8_t column, uint8_t data, uint8_t start, uint8_t end, OLED_ColorMode c) {
    static uint8_t t;
    if (page >= OLED_PAGE || column >= OLED_COLUMN) return;
    if (c) data = ~data;
    t = data | (0xff << (end + 1)) | (0xff >> (8 - start));
    OLED_GRAM[page][column] &= t;
    t = data & ~(0xff << (end + 1)) & ~(0xff >> (8 - start));
    OLED_GRAM[page][column] |= t;
}

void OLED_SetByte(uint8_t page, uint8_t column, uint8_t data, OLED_ColorMode c) {
    if (page >= OLED_PAGE || column >= OLED_COLUMN) return;
    OLED_GRAM[page][column] = c ? ~data : data;
}

void OLED_SetBits_Fine(uint8_t x, uint8_t y, uint8_t data, uint8_t len, OLED_ColorMode c) {
    uint8_t page = y / 8, bit = y % 8;
    if (bit + len > 8) { OLED_SetByte_Fine(page, x, data << bit, bit, 7, c);
        OLED_SetByte_Fine(page + 1, x, data >> (8 - bit), 0, len + bit - 1 - 8, c); }
    else OLED_SetByte_Fine(page, x, data << bit, bit, bit + len - 1, c);
}

void OLED_SetBits(uint8_t x, uint8_t y, uint8_t data, OLED_ColorMode c) {
    uint8_t page = y / 8, bit = y % 8;
    OLED_SetByte_Fine(page, x, data << bit, bit, 7, c);
    if (bit) OLED_SetByte_Fine(page + 1, x, data >> (8 - bit), 0, bit - 1, c);
}

void OLED_SetBlock(uint8_t x, uint8_t y, const uint8_t *d, uint8_t w, uint8_t h, OLED_ColorMode c) {
    uint8_t fr = h / 8, pb = h % 8;
    for (uint8_t i = 0; i < w; i++) for (uint8_t j = 0; j < fr; j++) OLED_SetBits(x + i, y + j * 8, d[i + j * w], c);
    if (pb) { uint16_t fn = w * fr; for (uint8_t i = 0; i < w; i++) OLED_SetBits_Fine(x + i, y + fr * 8, d[fn + i], pb, c); }
}

void OLED_DrawLine(uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2, OLED_ColorMode c) {
    static uint8_t t;
    if (x1 == x2) { if (y1 > y2) { t = y1; y1 = y2; y2 = t; }
        for (uint8_t y = y1; y <= y2; y++) OLED_SetPixel(x1, y, c); }
    else if (y1 == y2) { if (x1 > x2) { t = x1; x1 = x2; x2 = t; }
        for (uint8_t x = x1; x <= x2; x++) OLED_SetPixel(x, y1, c); }
    else { int16_t dx = x2 - x1, dy = y2 - y1, ux = ((dx > 0) << 1) - 1, uy = ((dy > 0) << 1) - 1, x = x1, y = y1, eps = 0;
        dx = abs(dx); dy = abs(dy);
        if (dx > dy) { for (x = x1; x != x2; x += ux) {
                OLED_SetPixel(x, y, c); eps += dy; if ((eps << 1) >= dx) { y += uy; eps -= dx; } } }
        else { for (y = y1; y != y2; y += uy) {
                OLED_SetPixel(x, y, c); eps += dx; if ((eps << 1) >= dy) { x += ux; eps -= dy; } } } }
}

void OLED_DrawRectangle(uint8_t x, uint8_t y, uint8_t w, uint8_t h, OLED_ColorMode c) {
    OLED_DrawLine(x, y, x + w, y, c); OLED_DrawLine(x, y + h, x + w, y + h, c);
    OLED_DrawLine(x, y, x, y + h, c); OLED_DrawLine(x + w, y, x + w, y + h, c);
}
void OLED_DrawFilledRectangle(uint8_t x, uint8_t y, uint8_t w, uint8_t h, OLED_ColorMode c)
    { for (uint8_t i = 0; i < h; i++) OLED_DrawLine(x, y + i, x + w, y + i, c); }
void OLED_DrawTriangle(uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2, uint8_t x3, uint8_t y3, OLED_ColorMode c)
    { OLED_DrawLine(x1, y1, x2, y2, c); OLED_DrawLine(x2, y2, x3, y3, c); OLED_DrawLine(x3, y3, x1, y1, c); }
void OLED_DrawCircle(uint8_t x, uint8_t y, uint8_t r, OLED_ColorMode c) {
    int16_t a = 0, b = r, di = 3 - (r << 1);
    while (a <= b) { OLED_SetPixel(x - b, y - a, c); OLED_SetPixel(x + b, y - a, c);
        OLED_SetPixel(x - a, y + b, c); OLED_SetPixel(x - a, y - b, c);
        OLED_SetPixel(x + b, y + a, c); OLED_SetPixel(x + a, y - b, c);
        OLED_SetPixel(x + a, y + b, c); OLED_SetPixel(x - b, y + a, c);
        a++; if (di < 0) di += 4 * a + 6; else { di += 10 + 4 * (a - b); b--; } }
}
void OLED_DrawImage(uint8_t x, uint8_t y, const Image *img, OLED_ColorMode c)
    { OLED_SetBlock(x, y, img->data, img->w, img->h, c); }

void OLED_PrintASCIIChar(uint8_t x, uint8_t y, char ch, const ASCIIFont *f, OLED_ColorMode c)
    { OLED_SetBlock(x, y, f->chars + (ch - ' ') * (((f->h + 7) / 8) * f->w), f->w, f->h, c); }
void OLED_PrintASCIIString(uint8_t x, uint8_t y, char *s, const ASCIIFont *f, OLED_ColorMode c)
    { while (*s) { OLED_PrintASCIIChar(x, y, *s, f, c); x += f->w; s++; } }

static uint8_t _utf8len(char *s) {
    if (!(s[0] & 0x80)) return 1; if ((s[0] & 0xE0) == 0xC0) return 2;
    if ((s[0] & 0xF0) == 0xE0) return 3; if ((s[0] & 0xF8) == 0xF0) return 4; return 0;
}
void OLED_PrintString(uint8_t x, uint8_t y, char *s, const Font *f, OLED_ColorMode c) {
    uint16_t i = 0; uint8_t ol = (((f->h + 7) / 8) * f->w) + 4;
    while (s[i]) { uint8_t found = 0, ul = _utf8len(s + i); if (!ul) break;
        for (uint8_t j = 0; j < f->len; j++) { uint8_t *h = (uint8_t *)f->chars + j * ol;
            if (!memcmp(s + i, h, ul)) { OLED_SetBlock(x, y, h + 4, f->w, f->h, c); found = 1; break; } }
        if (!found && ul == 1) OLED_PrintASCIIChar(x, y, s[i], f->ascii, c);
        else if (!found) OLED_PrintASCIIChar(x, y, ' ', f->ascii, c);
        x += f->ascii->w; i += ul; }
}
void OLED_ShowFloat(uint8_t x, uint8_t y, float v, uint8_t dp, const Font *f, OLED_ColorMode c)
    { char b[32]; sprintf(b, "%.*f", dp, v); OLED_PrintString(x, y, b, f, c); }
