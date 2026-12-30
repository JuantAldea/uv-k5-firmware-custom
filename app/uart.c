/* Copyright 2023 Dual Tachyon
 * https://github.com/DualTachyon
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 *     Unless required by applicable law or agreed to in writing, software
 *     distributed under the License is distributed on an "AS IS" BASIS,
 *     WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 *     See the License for the specific language governing permissions and
 *     limitations under the License.
 */

#include <string.h>

#if !defined(ENABLE_OVERLAY)
    #include "ARMCM0.h"
#endif
#ifdef ENABLE_FMRADIO
    #include "app/fm.h"
#endif
#include "app/uart.h"
#ifdef ENABLE_APRS
    #include "app/aprs_minimal.h"
#endif
#ifdef ENABLE_APRS_TX_TEST
    #include "app/aprs_tx_test.h"
#endif
#ifdef ENABLE_RS41_PC
    #include "app/rs41_serial.h"
#endif
#include "board.h"
#include "bsp/dp32g030/dma.h"
#include "bsp/dp32g030/gpio.h"
#include "driver/aes.h"
#include "driver/backlight.h"
#include "driver/bk4819.h"
#include "driver/crc.h"
#include "driver/eeprom.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "functions.h"
#include "misc.h"
#include "settings.h"
#include "version.h"
#ifdef ENABLE_UART_RC
    #include "app/app.h"          // APP_InjectKey (pulls radio.h / functions.h)
    #include "driver/keyboard.h"  // KEY_Code_t
    #include "driver/st7565.h"    // gStatusLine / gFrameBuffer for the display mirror
    #include "helper/battery.h"   // gBatteryVoltageAverage
    #include "ui/ui.h"            // gScreenToDisplay
#endif

#if defined(ENABLE_OVERLAY)
    #include "sram-overlay.h"
#endif

#define UNUSED(x) (void)(x)

#define DMA_INDEX(x, y) (((x) + (y)) % sizeof(UART_DMA_Buffer))

typedef struct {
    uint16_t ID;
    uint16_t Size;
} Header_t;

typedef struct {
    uint8_t  Padding[2];
    uint16_t ID;
} Footer_t;

typedef struct {
    Header_t Header;
    uint32_t Timestamp;
} CMD_0514_t;

typedef struct {
    Header_t Header;
    struct {
        char     Version[16];
        bool     bHasCustomAesKey;
        bool     bIsInLockScreen;
        uint8_t  Padding[2];
        uint32_t Challenge[4];
    } Data;
} REPLY_0514_t;

typedef struct {
    Header_t Header;
    uint16_t Offset;
    uint8_t  Size;
    uint8_t  Padding;
    uint32_t Timestamp;
} CMD_051B_t;

typedef struct {
    Header_t Header;
    struct {
        uint16_t Offset;
        uint8_t  Size;
        uint8_t  Padding;
        uint8_t  Data[128];
    } Data;
} REPLY_051B_t;

typedef struct {
    Header_t Header;
    uint16_t Offset;
    uint8_t  Size;
    bool     bAllowPassword;
    uint32_t Timestamp;
    uint8_t  Data[0];
} CMD_051D_t;

typedef struct {
    Header_t Header;
    struct {
        uint16_t Offset;
    } Data;
} REPLY_051D_t;

#ifdef ENABLE_EXTRA_UART_CMD
typedef struct {
    Header_t Header;
    struct {
        uint16_t RSSI;
        uint8_t  ExNoiseIndicator;
        uint8_t  GlitchIndicator;
    } Data;
} REPLY_0527_t;

typedef struct {
    Header_t Header;
    struct {
        uint16_t Voltage;
        uint16_t Current;
    } Data;
} REPLY_0529_t;

typedef struct {
    Header_t Header;
    uint32_t Response[4];
} CMD_052D_t;
#endif

typedef struct {
    Header_t Header;
    struct {
        bool bIsLocked;
        uint8_t Padding[3];
    } Data;
} REPLY_052D_t;


#ifdef ENABLE_EXTRA_UART_CMD
typedef struct {
    Header_t Header;
    uint32_t Timestamp;
} CMD_052F_t;
#endif

static const uint8_t Obfuscation[16] =
{
    0x16, 0x6C, 0x14, 0xE6, 0x2E, 0x91, 0x0D, 0x40, 0x21, 0x35, 0xD5, 0x40, 0x13, 0x03, 0xE9, 0x80
};

static union
{
    uint8_t Buffer[256];
    struct
    {
        Header_t Header;
        uint8_t Data[252];
    };
} UART_Command;

static uint32_t Timestamp;
static uint16_t gUART_WriteIndex;
static bool     bIsEncrypted = true;

static void SendReply(void *pReply, uint16_t Size)
{
    Header_t Header;
    Footer_t Footer;

    if (bIsEncrypted)
    {
        uint8_t     *pBytes = (uint8_t *)pReply;
        unsigned int i;
        for (i = 0; i < Size; i++)
            pBytes[i] ^= Obfuscation[i % 16];
    }

    Header.ID = 0xCDAB;
    Header.Size = Size;
    UART_Send(&Header, sizeof(Header));
    UART_Send(pReply, Size);

    if (bIsEncrypted)
    {
        Footer.Padding[0] = Obfuscation[(Size + 0) % 16] ^ 0xFF;
        Footer.Padding[1] = Obfuscation[(Size + 1) % 16] ^ 0xFF;
    }
    else
    {
        Footer.Padding[0] = 0xFF;
        Footer.Padding[1] = 0xFF;
    }
    Footer.ID = 0xBADC;

    UART_Send(&Footer, sizeof(Footer));
}

static void SendVersion(void)
{
    REPLY_0514_t Reply;

    Reply.Header.ID = 0x0515;
    Reply.Header.Size = sizeof(Reply.Data);
    strcpy(Reply.Data.Version, Version);
    Reply.Data.bHasCustomAesKey = bHasCustomAesKey;
    Reply.Data.bIsInLockScreen = bIsInLockScreen;
    Reply.Data.Challenge[0] = gChallenge[0];
    Reply.Data.Challenge[1] = gChallenge[1];
    Reply.Data.Challenge[2] = gChallenge[2];
    Reply.Data.Challenge[3] = gChallenge[3];

    SendReply(&Reply, sizeof(Reply));
}

#ifndef ENABLE_FEAT_F4HWN
static bool IsBadChallenge(const uint32_t *pKey, const uint32_t *pIn, const uint32_t *pResponse)
{
    unsigned int i;
    uint32_t     IV[4];

    IV[0] = 0;
    IV[1] = 0;
    IV[2] = 0;
    IV[3] = 0;

    AES_Encrypt(pKey, IV, pIn, IV, true);

    for (i = 0; i < 4; i++)
        if (IV[i] != pResponse[i])
            return true;

    return false;
}
#endif

// session init, sends back version info and state
// timestamp is a session id really
static void CMD_0514(const uint8_t *pBuffer)
{
    const CMD_0514_t *pCmd = (const CMD_0514_t *)pBuffer;

    Timestamp = pCmd->Timestamp;

    #ifdef ENABLE_FMRADIO
        gFmRadioCountdown_500ms = fm_radio_countdown_500ms;
    #endif

    gSerialConfigCountDown_500ms = 12; // 6 sec
    
    // turn the LCD backlight off
    BACKLIGHT_TurnOff();

    SendVersion();
}

// read eeprom
static void CMD_051B(const uint8_t *pBuffer)
{
    const CMD_051B_t *pCmd = (const CMD_051B_t *)pBuffer;
    REPLY_051B_t      Reply;
    bool              bLocked = false;

    if (pCmd->Timestamp != Timestamp)
        return;

    gSerialConfigCountDown_500ms = 12; // 6 sec

    #ifdef ENABLE_FMRADIO
        gFmRadioCountdown_500ms = fm_radio_countdown_500ms;
    #endif

    memset(&Reply, 0, sizeof(Reply));
    Reply.Header.ID   = 0x051C;
    Reply.Header.Size = pCmd->Size + 4;
    Reply.Data.Offset = pCmd->Offset;
    Reply.Data.Size   = pCmd->Size;

    if (bHasCustomAesKey)
        bLocked = gIsLocked;

    if (!bLocked)
        EEPROM_ReadBuffer(pCmd->Offset, Reply.Data.Data, pCmd->Size);

    SendReply(&Reply, pCmd->Size + 8);
}

// write eeprom
static void CMD_051D(const uint8_t *pBuffer)
{
    const CMD_051D_t *pCmd = (const CMD_051D_t *)pBuffer;
    REPLY_051D_t Reply;
    bool bReloadEeprom;
    bool bIsLocked;

    if (pCmd->Timestamp != Timestamp)
        return;

    gSerialConfigCountDown_500ms = 12; // 6 sec
    
    bReloadEeprom = false;

    #ifdef ENABLE_FMRADIO
        gFmRadioCountdown_500ms = fm_radio_countdown_500ms;
    #endif

    Reply.Header.ID   = 0x051E;
    Reply.Header.Size = sizeof(Reply.Data);
    Reply.Data.Offset = pCmd->Offset;

    bIsLocked = bHasCustomAesKey ? gIsLocked : bHasCustomAesKey;

    if (!bIsLocked)
    {
        unsigned int i;
        for (i = 0; i < (pCmd->Size / 8); i++)
        {
            const uint16_t Offset = pCmd->Offset + (i * 8U);

            if (Offset >= 0x0F30 && Offset < 0x0F40)
                if (!gIsLocked)
                    bReloadEeprom = true;

            if ((Offset < 0x0E98 || Offset >= 0x0EA0) || !bIsInLockScreen || pCmd->bAllowPassword)
                EEPROM_WriteBuffer(Offset, &pCmd->Data[i * 8U]);
        }

        if (bReloadEeprom)
            SETTINGS_InitEEPROM();
    }

    SendReply(&Reply, sizeof(Reply));
}

#ifdef ENABLE_EXTRA_UART_CMD
// read RSSI
static void CMD_0527(void)
{
    REPLY_0527_t Reply;

    Reply.Header.ID             = 0x0528;
    Reply.Header.Size           = sizeof(Reply.Data);
    Reply.Data.RSSI             = BK4819_ReadRegister(BK4819_REG_67) & 0x01FF;
    Reply.Data.ExNoiseIndicator = BK4819_ReadRegister(BK4819_REG_65) & 0x007F;
    Reply.Data.GlitchIndicator  = BK4819_ReadRegister(BK4819_REG_63);

    SendReply(&Reply, sizeof(Reply));
}

// read ADC
static void CMD_0529(void)
{
    REPLY_0529_t Reply;

    Reply.Header.ID   = 0x52A;
    Reply.Header.Size = sizeof(Reply.Data);

    // Original doesn't actually send current!
    BOARD_ADC_GetBatteryInfo(&Reply.Data.Voltage, &Reply.Data.Current);

    SendReply(&Reply, sizeof(Reply));
}

#ifndef ENABLE_FEAT_F4HWN
static void CMD_052D(const uint8_t *pBuffer)
{
    const CMD_052D_t *pCmd = (const CMD_052D_t *)pBuffer;
    REPLY_052D_t      Reply;
    bool              bIsLocked;

    #ifdef ENABLE_FMRADIO
        gFmRadioCountdown_500ms = fm_radio_countdown_500ms;
    #endif
    Reply.Header.ID   = 0x052E;
    Reply.Header.Size = sizeof(Reply.Data);

    bIsLocked = bHasCustomAesKey;

    if (!bIsLocked)
        bIsLocked = IsBadChallenge(gCustomAesKey, gChallenge, pCmd->Response);

    if (!bIsLocked)
    {
        bIsLocked = IsBadChallenge(gDefaultAesKey, gChallenge, pCmd->Response);
        if (bIsLocked)
            gTryCount++;
    }

    if (gTryCount < 3)
    {
        if (!bIsLocked)
            gTryCount = 0;
    }
    else
    {
        gTryCount = 3;
        bIsLocked = true;
    }
    
    gIsLocked            = bIsLocked;
    Reply.Data.bIsLocked = bIsLocked;

    SendReply(&Reply, sizeof(Reply));
}
#endif

// session init, sends back version info and state
// timestamp is a session id really
// this command also disables dual watch, crossband, 
// DTMF side tones, freq reverse, PTT ID, DTMF decoding, frequency offset
// exits power save, sets main VFO to upper,
static void CMD_052F(const uint8_t *pBuffer)
{
    const CMD_052F_t *pCmd = (const CMD_052F_t *)pBuffer;

    gEeprom.DUAL_WATCH                               = DUAL_WATCH_OFF;
    gEeprom.CROSS_BAND_RX_TX                         = CROSS_BAND_OFF;
    gEeprom.RX_VFO                                   = 0;
    gEeprom.DTMF_SIDE_TONE                           = false;
    gEeprom.VfoInfo[0].FrequencyReverse              = false;
    gEeprom.VfoInfo[0].pRX                           = &gEeprom.VfoInfo[0].freq_config_RX;
    gEeprom.VfoInfo[0].pTX                           = &gEeprom.VfoInfo[0].freq_config_TX;
    gEeprom.VfoInfo[0].TX_OFFSET_FREQUENCY_DIRECTION = TX_OFFSET_FREQUENCY_DIRECTION_OFF;
    gEeprom.VfoInfo[0].DTMF_PTT_ID_TX_MODE           = PTT_ID_OFF;
#ifdef ENABLE_DTMF_CALLING
    gEeprom.VfoInfo[0].DTMF_DECODING_ENABLE          = false;
#endif

    #ifdef ENABLE_NOAA
        gIsNoaaMode = false;
    #endif

    if (gCurrentFunction == FUNCTION_POWER_SAVE)
        FUNCTION_Select(FUNCTION_FOREGROUND);

    gSerialConfigCountDown_500ms = 12; // 6 sec

    Timestamp = pCmd->Timestamp;

    // turn the LCD backlight off
    BACKLIGHT_TurnOff();

    SendVersion();
}
#endif

#ifdef ENABLE_UART_RW_BK_REGS
static void CMD_0601_ReadBK4819Reg(const uint8_t *pBuffer)
{
    typedef struct  __attribute__((__packed__)) {
        Header_t header;
        uint8_t reg;
    } CMD_0601_t;

    CMD_0601_t *cmd = (CMD_0601_t*) pBuffer;

    struct __attribute__((__packed__)) {
        Header_t header;
        struct __attribute__((__packed__)) {
            uint8_t reg;
            uint16_t value;
        } data;
    } reply;

    reply.header.ID = 0x0601;
    reply.header.Size = sizeof(reply.data);
    reply.data.reg = cmd->reg;
    reply.data.value = BK4819_ReadRegister(cmd->reg);
    SendReply(&reply, sizeof(reply));
}

static void CMD_0602_WriteBK4819Reg(const uint8_t *pBuffer)
{
    typedef struct __attribute__((__packed__)) {
        Header_t header;
        uint8_t reg;
        uint16_t value;
    } CMD_0602_t;

    CMD_0602_t *cmd = (CMD_0602_t*) pBuffer;
    BK4819_WriteRegister(cmd->reg, cmd->value);
}
#endif

bool UART_IsCommandAvailable(void)
{
    uint16_t Index;
    uint16_t TailIndex;
    uint16_t Size;
    uint16_t CRC;
    uint16_t CommandLength;
    uint16_t DmaLength = DMA_CH0->ST & 0xFFFU;

    while (1)
    {
        if (gUART_WriteIndex == DmaLength)
            return false;

        while (gUART_WriteIndex != DmaLength && UART_DMA_Buffer[gUART_WriteIndex] != 0xABU)
            gUART_WriteIndex = DMA_INDEX(gUART_WriteIndex, 1);

        if (gUART_WriteIndex == DmaLength)
            return false;

        if (gUART_WriteIndex < DmaLength)
            CommandLength = DmaLength - gUART_WriteIndex;
        else
            CommandLength = (DmaLength + sizeof(UART_DMA_Buffer)) - gUART_WriteIndex;

        if (CommandLength < 8)
            return 0;

        if (UART_DMA_Buffer[DMA_INDEX(gUART_WriteIndex, 1)] == 0xCD)
            break;

        gUART_WriteIndex = DMA_INDEX(gUART_WriteIndex, 1);
    }

    Index = DMA_INDEX(gUART_WriteIndex, 2);
    Size  = (UART_DMA_Buffer[DMA_INDEX(Index, 1)] << 8) | UART_DMA_Buffer[Index];

    if ((Size + 8u) > sizeof(UART_DMA_Buffer))
    {
        gUART_WriteIndex = DmaLength;
        return false;
    }

    if (CommandLength < (Size + 8))
        return false;

    Index     = DMA_INDEX(Index, 2);
    TailIndex = DMA_INDEX(Index, Size + 2);

    if (UART_DMA_Buffer[TailIndex] != 0xDC || UART_DMA_Buffer[DMA_INDEX(TailIndex, 1)] != 0xBA)
    {
        gUART_WriteIndex = DmaLength;
        return false;
    }

    if (TailIndex < Index)
    {
        const uint16_t ChunkSize = sizeof(UART_DMA_Buffer) - Index;
        memcpy(UART_Command.Buffer, UART_DMA_Buffer + Index, ChunkSize);
        memcpy(UART_Command.Buffer + ChunkSize, UART_DMA_Buffer, TailIndex);
    }
    else
        memcpy(UART_Command.Buffer, UART_DMA_Buffer + Index, TailIndex - Index);

    TailIndex = DMA_INDEX(TailIndex, 2);
    if (TailIndex < gUART_WriteIndex)
    {
        memset(UART_DMA_Buffer + gUART_WriteIndex, 0, sizeof(UART_DMA_Buffer) - gUART_WriteIndex);
        memset(UART_DMA_Buffer, 0, TailIndex);
    }
    else
        memset(UART_DMA_Buffer + gUART_WriteIndex, 0, TailIndex - gUART_WriteIndex);

    gUART_WriteIndex = TailIndex;

    if (UART_Command.Header.ID == 0x0514)
        bIsEncrypted = false;

    if (UART_Command.Header.ID == 0x6902)
        bIsEncrypted = true;

    if (bIsEncrypted)
    {
        unsigned int i;
        for (i = 0; i < (Size + 2u); i++)
            UART_Command.Buffer[i] ^= Obfuscation[i % 16];
    }
    
    CRC = UART_Command.Buffer[Size] | (UART_Command.Buffer[Size + 1] << 8);

    return (CRC_Calculate(UART_Command.Buffer, Size) != CRC) ? false : true;
}

#if defined(ENABLE_APRS_TX_PC) || defined(ENABLE_APRS_RX_PC)
typedef struct {
    Header_t Header;
    uint8_t  Ok;
    uint8_t  Padding[3];
} REPLY_ack_t;

static void APRS_Reply(uint16_t ID, bool ok)
{
    REPLY_ack_t Reply = {.Header = {.ID = ID, .Size = sizeof(Reply) - sizeof(Header_t)}, .Ok = ok};
    SendReply(&Reply, sizeof(Reply));
}

// 0x0706: switch APRS listening on/off.  Data = { uint8_t On }.  acks 0x0707.
// Only the flag is touched: the main loop calls APRS_Task()/APRS_StopListening()
// from it every pass, so arming, disarming and the power-save guard follow.
static void CMD_APRS_SetOn(const uint8_t *pBuffer)
{
    gEeprom.APRS_ON = pBuffer[sizeof(Header_t)] ? true : false;
    APRS_ResetBeaconTimer();
    SETTINGS_SaveAPRS();
    APRS_Reply(0x0707, true);
}
#endif

#ifdef ENABLE_APRS_RX_PC
// 0x070A: how the receiver is doing, no payload. The packets themselves come by
// themselves as text, "APRSRAW:" and "APRS:": see APRS_EmitRaw(). Answered with
// 0x070B. The frequency is the main screen's, in 10 Hz.
static void CMD_APRS_RxStatus(void)
{
    struct {
        Header_t Header;
        uint32_t Frequency;
        uint16_t Captures, Decoded;
        uint8_t  On, Mode;
        int16_t  Rssi_dBm;
    } Reply = {.Header = {.ID = 0x070B, .Size = sizeof(Reply) - sizeof(Header_t)}};

    Reply.Frequency = gRxVfo->pRX->Frequency;
    Reply.Mode      = gRxVfo->Modulation;
    Reply.On        = gEeprom.APRS_ON;
    Reply.Rssi_dBm  = BK4819_GetRSSI_dBm();
    APRS_RxCounts(&Reply.Captures, &Reply.Decoded);
    SendReply(&Reply, sizeof(Reply));
}
#endif

#ifdef ENABLE_APRS_TX_PC
// 0x0700: send an APRS message.  Data = dest[10] + text[30] (both NUL-padded).
typedef struct {
    Header_t Header;
    char     Dest[10];
    char     Text[30];
} CMD_0700_t;

// 0x0702: transmit a position beacon from the stored location (no payload).
// All of these say whether the packet went out.

// 0x0704: beacon a supplied position (micro-degrees, e.g. live GPS from a
// Web Serial / WebUSB page).  acks 0x0705.
typedef struct {
    Header_t Header;
    int32_t  Lat;   // degrees * 1e6
    int32_t  Lon;   // degrees * 1e6
} CMD_0704_t;

static void CMD_APRS_BeaconAt(const uint8_t *pBuffer)
{
    const CMD_0704_t *pCmd = (const CMD_0704_t *)pBuffer;

    APRS_Reply(0x0705, APRS_BeaconAt(pCmd->Lat, pCmd->Lon));
}

// 0x0708: transmit a raw AX.25 frame supplied by the host (KISS TNC mode).
// Data = the frame WITHOUT its FCS, which the radio appends. acks 0x0709 with
// Ok=0 if the frame is malformed, too long for the bitstream buffer, or the
// radio is busy — the host must be told, not left to assume it went out.
static void CMD_APRS_TxRaw(const uint8_t *pBuffer, uint16_t size)
{
    APRS_Reply(0x0709, APRS_QueueRawFrame(&pBuffer[sizeof(Header_t)], size));
}

static void CMD_APRS_Send(const uint8_t *pBuffer, bool beacon)
{
    bool ok;

    if (!beacon) {
#ifdef ENABLE_APRS_MSG
        const CMD_0700_t *pCmd = (const CMD_0700_t *)pBuffer;
        memcpy(gAPRS_MsgTo,   pCmd->Dest, 9);  gAPRS_MsgTo[9]   = 0;
        memcpy(gAPRS_MsgText, pCmd->Text, 30); gAPRS_MsgText[30] = 0;
        gAPRS_MsgDirty = true;   // a PC-sent message is always a new one
        ok = APRS_SendMessage();
#else
        (void)pBuffer;
        ok = false;   // ENABLE_APRS_MSG=0: message send isn't built in
#endif
    } else {
        ok = APRS_TransmitNow();
    }

    APRS_Reply(beacon ? 0x0703 : 0x0701, ok);
}
#endif

#ifdef ENABLE_UART_RC
// ---- Radio remote control: key injection, state, TX helpers, display mirror ----

// 0x0B01: inject a key event.  Data = { Key, Flags } (bit0 pressed, bit1 held).
typedef struct {
    Header_t Header;
    uint8_t  Key;
    uint8_t  Flags;
} CMD_0B01_t;

// 0x0B81: generic ACK for the key / set commands.
typedef struct {
    Header_t Header;
    uint16_t Command;
    uint8_t  Result;
    uint8_t  Padding;
} REPLY_0B81_t;

// 0x0B82: reply to 0x0B02 (get state).
typedef struct {
    Header_t Header;
    uint8_t  TxVfo;
    uint8_t  Screen;
    uint8_t  Function;
    uint8_t  IsTransmit;
    uint32_t RxFrequency;   // 10 Hz units
    uint32_t TxFrequency;   // 10 Hz units
    uint8_t  Modulation;    // 0 FM, 1 AM, 2 USB
    uint8_t  Bandwidth;     // 0 wide, 1 narrow
    uint8_t  Power;         // OUTPUT_POWER_*
    uint8_t  Channel;
    uint8_t  Squelch;
    uint8_t  Padding;
    uint16_t Rssi;
    uint16_t BatteryMv;
} REPLY_0B82_t;

// 0x0B03/04/05: single-byte setter payload.
typedef struct {
    Header_t Header;
    uint8_t  Value;
} CMD_0Bset_t;

static void RC_Ack(uint16_t cmd, uint8_t ok)
{
    REPLY_0B81_t Reply;
    Reply.Header.ID   = 0x0B81;
    Reply.Header.Size = sizeof(Reply) - sizeof(Header_t);
    Reply.Command     = cmd;
    Reply.Result      = ok;
    Reply.Padding     = 0;
    SendReply(&Reply, sizeof(Reply));
}

static void CMD_0B01_InjectKey(const uint8_t *pBuffer)
{
    const CMD_0B01_t *pCmd = (const CMD_0B01_t *)pBuffer;
    if (pCmd->Key > KEY_SIDE1) { RC_Ack(0x0B01, 0); return; }
    APP_InjectKey((KEY_Code_t)pCmd->Key,
                  (pCmd->Flags & 1u) ? true : false,
                  (pCmd->Flags & 2u) ? true : false);
    RC_Ack(0x0B01, 1);
}

static void CMD_0B02_GetState(void)
{
    REPLY_0B82_t Reply;
    VFO_Info_t *vfo = gCurrentVfo ? gCurrentVfo : gTxVfo;

    memset(&Reply, 0, sizeof(Reply));
    Reply.Header.ID   = 0x0B82;
    Reply.Header.Size = sizeof(Reply) - sizeof(Header_t);
    Reply.TxVfo       = gEeprom.TX_VFO;
    Reply.Screen      = (uint8_t)gScreenToDisplay;
    Reply.Function    = (uint8_t)gCurrentFunction;
    Reply.IsTransmit  = (gCurrentFunction == FUNCTION_TRANSMIT) ? 1 : 0;
    if (vfo != NULL) {
        Reply.RxFrequency = (vfo->pRX != NULL) ? vfo->pRX->Frequency : 0;
        Reply.TxFrequency = (vfo->pTX != NULL) ? vfo->pTX->Frequency : 0;
        Reply.Modulation  = (uint8_t)vfo->Modulation;
        Reply.Bandwidth   = vfo->CHANNEL_BANDWIDTH;
        Reply.Power       = vfo->OUTPUT_POWER;
        Reply.Channel     = vfo->CHANNEL_SAVE;
    }
    Reply.Squelch   = gEeprom.SQUELCH_LEVEL;
    Reply.Rssi      = BK4819_GetRSSI();
    Reply.BatteryMv = (uint16_t)(gBatteryVoltageAverage * 10u); // centivolts -> mV
    SendReply(&Reply, sizeof(Reply));
}

static void CMD_0B03_SetPower(const uint8_t *pBuffer)
{
    const CMD_0Bset_t *pCmd = (const CMD_0Bset_t *)pBuffer;
    if (pCmd->Value > OUTPUT_POWER_HIGH || gTxVfo == NULL) { RC_Ack(0x0B03, 0); return; }
    gTxVfo->OUTPUT_POWER = pCmd->Value;
    RADIO_ConfigureSquelchAndOutputPower(gTxVfo);
    RADIO_SetupRegisters(true);
    gRequestSaveChannel = 1;
    RC_Ack(0x0B03, 1);
}

static void CMD_0B04_SetBandwidth(const uint8_t *pBuffer)
{
    const CMD_0Bset_t *pCmd = (const CMD_0Bset_t *)pBuffer;
    if (pCmd->Value > 1 || gTxVfo == NULL) { RC_Ack(0x0B04, 0); return; }
    gTxVfo->CHANNEL_BANDWIDTH = pCmd->Value;
    RADIO_SetupRegisters(true);
    gRequestSaveChannel = 1;
    RC_Ack(0x0B04, 1);
}

static void CMD_0B05_SetModulation(const uint8_t *pBuffer)
{
    const CMD_0Bset_t *pCmd = (const CMD_0Bset_t *)pBuffer;
    if (pCmd->Value >= MODULATION_UKNOWN || gTxVfo == NULL) { RC_Ack(0x0B05, 0); return; }
    gTxVfo->Modulation = (ModulationMode_t)pCmd->Value;
    RADIO_SetupRegisters(true);
    gRequestSaveChannel = 1;
    RC_Ack(0x0B05, 1);
}

// 0x0A03: push one raw display frame - marker 0xAB 0xED then the live
// 1024-byte paged framebuffer (gStatusLine = page 0, gFrameBuffer = pages 1..7).
//
// UART_Send() busy-waits per byte and UART_HandleCommand() runs under
// __disable_irq(), so one frame holds every interrupt off for ~270 ms at
// 38400 baud.  The radio survives that, but an APRS packet being captured does
// not: the FSK FIFO interrupts are missed and the frame is lost.  So the mirror
// pauses whenever APRS listening is on - it answers nothing and the host shows
// a note.  Turn APRS off in the menu to use the live screen.
static void CMD_0A03_Screen(void)
{
#ifdef ENABLE_APRS
    if (gEeprom.APRS_ON)
        return;
#endif
    static const uint8_t marker[2] = { 0xAB, 0xED };
    UART_Send(marker, sizeof(marker));
    UART_Send(gStatusLine, LCD_WIDTH);                 // 128 bytes
    UART_Send(gFrameBuffer, FRAME_LINES * LCD_WIDTH);  // 896 bytes
}
#endif  // ENABLE_UART_RC

#ifdef ENABLE_RS41_PC
// 0x0720: half a frame to send. Data = { uint8_t Half; uint8_t Pad; 160 bytes }.
// 0x0722: PTT and power. Data = { uint8_t On; uint8_t Power }.
// 0x0724: the frequency. Data = { uint32_t Frequency }, in 10 Hz, 0 to ask.
// 0x0726: the screen. Data = { uint8_t Action; uint8_t Pad[3] }: open, close or ask.
// They answer with ID + 1: { uint8_t Result; uint8_t Waiting; uint8_t Pad[2] }, see
// app/rs41_serial.h; Waiting: there is a frame that hasn't gone out yet, or for
// 0x0726, the screen is open. 0x0725 has the frequency after that.
static void CMD_RS41(const uint8_t *pBuffer, uint16_t ID, uint16_t Size)
{
    struct {
        Header_t Header;
        uint8_t  Result, Waiting, Pad[2];
    } Reply = {.Header = {.ID = ID + 1u, .Size = 4}};
    const uint8_t *pData = pBuffer + sizeof(Header_t);

    if (ID == 0x0724) {
        struct {
            Header_t Header;
            uint8_t  Result, Pad[3];
            uint32_t Frequency;
        } Tuned = {.Header = {.ID = ID + 1u, .Size = 8}};
        if (Size != sizeof(Tuned.Frequency))
            return;
        memcpy(&Tuned.Frequency, pData, sizeof(Tuned.Frequency));
        Tuned.Result = RS41_SerialTune(&Tuned.Frequency);
        SendReply(&Tuned, sizeof(Tuned));
        return;
    }

    if (ID == 0x0726) {
        Reply.Result  = RS41_SerialScreen(pData[0]);
        Reply.Waiting = RS41_SerialIsOpen();
    }
#ifdef ENABLE_RS41_TX_PC
    else {
        if (ID == 0x0722)
            Reply.Result = RS41_SerialPtt(pData[0], pData[1]);
        else if (Size == 2u + RS41_SERIAL_HALF)
            Reply.Result = RS41_SerialHalf(pData[0], pData + 2);
        else
            return;
        Reply.Waiting = RS41_SerialFrame() != NULL;
    }
#endif
    SendReply(&Reply, sizeof(Reply));
}
#endif

#ifdef ENABLE_APRS_TX_TEST
// 0x0740: the APRS test screen, answered with 0x0741: see app/aprs_tx_test.h. The
// reply has a CRC of its own, since this protocol's replies have none and the PC
// takes the frequency from it.
static void CMD_APRS_Test(const uint8_t *pBuffer, uint16_t Size)
{
    APRS_TestCommand_t Command;
    struct {
        Header_t         Header;
        APRS_TestReply_t Data;
        uint16_t         Crc, Pad;
    } Reply = {.Header = {.ID = 0x0741, .Size = sizeof(Reply) - sizeof(Header_t)}};

    if (Size != sizeof(Command))
        return;
    memcpy(&Command, pBuffer + sizeof(Header_t), sizeof(Command));
    APRS_TestCommand(&Command, &Reply.Data);
    Reply.Crc = CRC_Calculate(&Reply.Data, sizeof(Reply.Data));
    SendReply(&Reply, sizeof(Reply));
}
#endif

void UART_HandleCommand(void)
{
    switch (UART_Command.Header.ID)
    {
        case 0x0514:
            CMD_0514(UART_Command.Buffer);
            break;
    
        case 0x051B:
            CMD_051B(UART_Command.Buffer);
            break;
    
        case 0x051D:
            CMD_051D(UART_Command.Buffer);
            break;
    
        case 0x051F:    // Not implementing non-authentic command
            break;
    
        case 0x0521:    // Not implementing non-authentic command
            break;

#ifdef ENABLE_EXTRA_UART_CMD
        case 0x0527:
            CMD_0527();
            break;
    
        case 0x0529:
            CMD_0529();
            break;
            
        #ifndef ENABLE_FEAT_F4HWN
            case 0x052D:
                CMD_052D(UART_Command.Buffer);
                break;
        #endif
    
        case 0x052F:
            CMD_052F(UART_Command.Buffer);
            break;
#endif
    
#ifdef ENABLE_APRS_TX_PC
        case 0x0700:
            CMD_APRS_Send(UART_Command.Buffer, false);
            break;

        case 0x0702:
            CMD_APRS_Send(UART_Command.Buffer, true);
            break;

        case 0x0704:
            CMD_APRS_BeaconAt(UART_Command.Buffer);
            break;

        case 0x0708:
            CMD_APRS_TxRaw(UART_Command.Buffer, UART_Command.Header.Size);
            break;
#endif

#if defined(ENABLE_APRS_TX_PC) || defined(ENABLE_APRS_RX_PC)
        case 0x0706:
            CMD_APRS_SetOn(UART_Command.Buffer);
            break;
#endif

#ifdef ENABLE_APRS_RX_PC
        case 0x070A:
            CMD_APRS_RxStatus();
            break;
#endif

#ifdef ENABLE_APRS_TX_TEST
        case 0x0740:
            CMD_APRS_Test(UART_Command.Buffer, UART_Command.Header.Size);
            break;
#endif

#ifdef ENABLE_RS41_PC
#ifdef ENABLE_RS41_TX_PC
        case 0x0720:
        case 0x0722:
#endif
        case 0x0724:
        case 0x0726:
            CMD_RS41(UART_Command.Buffer, UART_Command.Header.ID, UART_Command.Header.Size);
            break;
#endif

#ifdef ENABLE_UART_RC
        case 0x0A03:
            CMD_0A03_Screen();
            break;

        case 0x0B01:
            CMD_0B01_InjectKey(UART_Command.Buffer);
            break;

        case 0x0B02:
            CMD_0B02_GetState();
            break;

        case 0x0B03:
            CMD_0B03_SetPower(UART_Command.Buffer);
            break;

        case 0x0B04:
            CMD_0B04_SetBandwidth(UART_Command.Buffer);
            break;

        case 0x0B05:
            CMD_0B05_SetModulation(UART_Command.Buffer);
            break;
#endif

        case 0x05DD: // reset
            #if defined(ENABLE_OVERLAY)
                overlay_FLASH_RebootToBootloader();
            #else
                NVIC_SystemReset();
            #endif
            break;
            
#ifdef ENABLE_UART_RW_BK_REGS
        case 0x0601:
            CMD_0601_ReadBK4819Reg(UART_Command.Buffer);
            break;
        
        case 0x0602:
            CMD_0602_WriteBK4819Reg(UART_Command.Buffer);
            break;
#endif
    }
    #ifdef ENABLE_FEAT_F4HWN_SCREENSHOT
        gUART_LockScreenshot = 20; // lock screenshot
    #endif
}
