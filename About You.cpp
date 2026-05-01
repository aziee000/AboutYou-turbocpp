#include <graph.h>
#include <dos.h>
#include <conio.h>
#include <stdio.h>
#include <stdlib.h>
#include <alloc.h>
#include <dir.h>
#include <mem.h>
#include <string.h>

#define DMA_BUF_SIZE    8192
#define DMA8_MASK_REG    0x0A
#define DMA8_MODE_REG    0x0B
#define DMA8_FF_REG      0x0C
#define DMA16_MASK_REG   0xD4
#define DMA16_MODE_REG   0xD6
#define DMA16_FF_REG     0xD8
#define DMA0_ADDR        0x00
#define DMA0_COUNT       0x01
#define DMA0_PAGE        0x87
#define DMA1_ADDR        0x02
#define DMA1_COUNT       0x03
#define DMA1_PAGE        0x83
#define DMA3_ADDR        0x06
#define DMA3_COUNT       0x07
#define DMA3_PAGE        0x82
#define DMA5_ADDR        0xC4
#define DMA5_COUNT       0xC6
#define DMA5_PAGE        0x8B
#define DMA6_ADDR        0xC8
#define DMA6_COUNT       0xCA
#define DMA6_PAGE        0x89
#define DMA7_ADDR        0xCC
#define DMA7_COUNT       0xCE
#define DMA7_PAGE        0x8A
#define DSP_RESET               0x06
#define DSP_READ_DATA           0x0A
#define DSP_WRITE_DATA          0x0C
#define DSP_WRITE_STATUS        0x0C
#define DSP_DATA_AVAIL          0x0E
#define DSP_INT_ACK_8BIT        0x0E
#define DSP_INT_ACK_16BIT       0x0F
#define DSP_CMD_SPKR_ON         0xD1
#define DSP_CMD_SPKR_OFF        0xD3
#define DSP_CMD_PAUSE_8BIT      0xD0
#define DSP_CMD_PAUSE_16BIT     0xD5
#define DSP_CMD_EXIT_AUTO_8     0xDA
#define DSP_CMD_EXIT_AUTO_16    0xD9
#define DSP_CMD_SET_SAMPLERATE  0x41
#define DSP_CMD_GET_VERSION     0xE1
#define DSP_CMD_8BIT_OUT_SINGLE 0x14
#define DSP_CMD_8BIT_OUT_AUTO   0x1C
#define DSP_CMD_16BIT_OUT_SINGLE 0xB0
#define DSP_CMD_16BIT_OUT_AUTO   0xB6
#define AUTO_INIT        1
#define SINGLE_CYCLE     0
#define MONO             0
#define STEREO           1
#define FAIL             0
#define SUCCESS          1
#define TRUE             1
#define FALSE            0
#define MIXER_ADDR       0x04
#define MIXER_DATA       0x05
#define MASTER_VOLUME    0x22
#define VOICE_VOLUME     0x04
#define MIC_VOLUME       0x0A
#define PIC_MASK         0x21
#define PIC_MODE         0x20
#define PIC_EOI          0x20
#ifndef SVGA1024x768x256
#define SVGA1024x768x256 6
#endif

typedef struct {
    unsigned char type[2];
    unsigned long size;
    unsigned int reserved1;
    unsigned int reserved2;
    unsigned long offset;
} Header;

typedef struct {
    unsigned long size;
    unsigned long width;
    unsigned long height;
    unsigned int planes;
    unsigned int bitCount;
    unsigned long compression;
    unsigned long sizeImage;
    unsigned long xPelsPerMeter;
    unsigned long yPelsPerMeter;
    unsigned long clrUsed;
    unsigned long clrImportant;
} InfoHeader;

struct WAVEHDR {
    char            format[4];
    unsigned long   f_len;
    char            wave_fmt[8];
    unsigned long   fmt_len;
    unsigned short  fmt_tag;
    unsigned short  channel;
    unsigned long   samples_per_sec;
    unsigned long   avg_bytes_per_sec;
    unsigned short  blk_align;
    unsigned short  bits_per_sample;
    char            data[4];
    unsigned long   data_len;
} wavehdr;

FILE *FileToPlay;
int   BufToFill;
unsigned char *DMABuffer;
volatile char gBufNowPlaying = 0;
volatile char gEndOfFile = 0;
volatile char gLastBufferDonePlaying = 0;
volatile char gSecondToLastBufferPlayed = 0;
char  Mode = 0, g16BitDMA = 0;
int   Base = 0x220, DSP_Ver = 0;
unsigned long gNoOfBytesLeftInFile;
unsigned long gTargetTime = 0;
unsigned long gTotalBytesRead = 0;
int OldY[2048];
int ImgLeft, ImgRight, ImgTop, ImgBottom;
unsigned long gTotalSeconds = 0;
int gLastDisplayedSec = -1;
int IRQNumber;
int MaskSave;
void interrupt (*IRQSave)(...);
void Shutdown(void);


void DSPOut(int, int);
char ResetDSP(int);
char GetBlasterEnv(int *, int *, int *);
char InitDMADSP(unsigned long, int, int);
unsigned int FillHalfOfBuffer(int *, FILE *, unsigned char *);
unsigned long AllocateDMABuffer(unsigned char **);
unsigned long OnSamePage(unsigned char *);
void Play(unsigned int, char);
void SetMixer(void);
void interrupt DMAOutputISR(void);
int Chk_hdr(FILE *);
int huge DetectVGA256();
void SetDAC(int, unsigned char, unsigned char, unsigned char);
void LoadBMP(char *, int, int);
void UpdateLyrics(int, int, char *);
void ServiceAudio(void);
void SmartDelay(unsigned long);
void DrawVisualizer(void);

void DSPOut(int IOBasePort, int WriteValue) {
    while ((inp(IOBasePort + DSP_WRITE_STATUS) & 0x80) != 0);
    outp(IOBasePort + DSP_WRITE_DATA, WriteValue);
}

char ResetDSP(int IOBasePort) {
    outp(IOBasePort + DSP_RESET, 1);
    delay(10);
    outp(IOBasePort + DSP_RESET, 0);
    int retry = 2000;
    while (retry > 0) {
        if ((inp(IOBasePort + DSP_DATA_AVAIL) & 0x80) != 0) {
             if (inp(IOBasePort + DSP_READ_DATA) == 0xAA) {
                 DSPOut(IOBasePort, DSP_CMD_GET_VERSION);
                 retry = 2000;
                 while(!(inp(IOBasePort + DSP_DATA_AVAIL) & 0x80) && retry--);
                 if (retry <= 0) return FAIL;
                 DSP_Ver = inp(IOBasePort + DSP_READ_DATA);
                 while(!(inp(IOBasePort + DSP_DATA_AVAIL) & 0x80));
                 inp(IOBasePort + DSP_READ_DATA);
                 return SUCCESS;
             }
        }
        retry--;
    }
    return FAIL;
}

void SetMixer(void) {
    outp(Base + MIXER_ADDR, MIC_VOLUME);
    outp(Base + MIXER_DATA, 0x00);
    outp(Base + MIXER_ADDR, VOICE_VOLUME);
    outp(Base + MIXER_DATA, 0xFF);
    outp(Base + MIXER_ADDR, MASTER_VOLUME);
    outp(Base + MIXER_DATA, 0xFF);
}

int Chk_hdr(FILE * FileToPlay) {
    memset (&wavehdr, 0, sizeof(wavehdr));
    fread(&wavehdr, 44, 1, FileToPlay);
    if (memcmp(wavehdr.format, "RIFF", 4)) return 1;
    if (memcmp(wavehdr.wave_fmt, "WAVE", 4)) return 1;
    if (memcmp(wavehdr.data, "data", 4)) {
        if (memcmp(wavehdr.data, "fact", 4) == 0 || memcmp(wavehdr.data, "LIST", 4) == 0) {
             int sanity_checks = 0;
             while(wavehdr.data_len > 0 && sanity_checks < 10) {
                fseek(FileToPlay, wavehdr.data_len, SEEK_CUR);
                if(fread(wavehdr.data, 8, 1, FileToPlay) != 1) return 1;
                if(memcmp(wavehdr.data, "data", 4) == 0) break;
                sanity_checks++;
             }
             if (memcmp(wavehdr.data, "data", 4)) return 1;
        }
    }
    if (wavehdr.channel > 2) return 1;
    return 0;
}

void Play(unsigned int BytesLeftToPlay, char DMAMode) {
    if(BytesLeftToPlay <= 1 && g16BitDMA) BytesLeftToPlay = 2;
    else if (BytesLeftToPlay == 0 && !g16BitDMA) BytesLeftToPlay = 1;
    DSPOut(Base, DSP_CMD_SET_SAMPLERATE);
    DSPOut(Base, (int) ((wavehdr.samples_per_sec & 0xFF00) >> 8));
    DSPOut(Base, (int) (wavehdr.samples_per_sec & 0x00FF));
    if(g16BitDMA) {
        if (DMAMode == AUTO_INIT) DSPOut(Base, DSP_CMD_16BIT_OUT_AUTO);
        else DSPOut(Base, DSP_CMD_16BIT_OUT_SINGLE);
        DSPOut(Base, (Mode == MONO) ? 0x10 : 0x30);
        unsigned int samples = (BytesLeftToPlay / 2) - 1;
        DSPOut(Base, samples & 0xFF);
        DSPOut(Base, samples >> 8);
    } else {
        if (DMAMode == AUTO_INIT) DSPOut(Base, 0xC6); 
        else DSPOut(Base, 0xC0); 
        DSPOut(Base, (Mode == MONO) ? 0x00 : 0x20);
        unsigned int len = BytesLeftToPlay - 1;
        DSPOut(Base, len & 0xFF);
        DSPOut(Base, len >> 8);
    }
}

unsigned int FillHalfOfBuffer(int *BufToFill, FILE *FileToPlay, unsigned char *DMABuffer) {
    unsigned int Count;
    unsigned char *Target = DMABuffer;
    if (*BufToFill == 1) Target += DMA_BUF_SIZE / 2;
    if(gNoOfBytesLeftInFile < DMA_BUF_SIZE/2) {
        fread(Target, gNoOfBytesLeftInFile, 1, FileToPlay);
        unsigned char silence = (wavehdr.bits_per_sample == 16) ? 0 : 0x80;
        memset(Target + gNoOfBytesLeftInFile, silence, (DMA_BUF_SIZE/2) - gNoOfBytesLeftInFile);
        Count = gNoOfBytesLeftInFile;
        gNoOfBytesLeftInFile = 0;
        gEndOfFile = TRUE;
    } else {
        fread(Target, DMA_BUF_SIZE/2, 1, FileToPlay);
        Count = DMA_BUF_SIZE/2;
        gNoOfBytesLeftInFile -= DMA_BUF_SIZE/2;
    }
    gTotalBytesRead += Count;
    *BufToFill ^= 1; 
    return(Count);
}

void interrupt DMAOutputISR(void) {
    if (g16BitDMA) inp(Base + DSP_INT_ACK_16BIT);
    else inp(Base + DSP_INT_ACK_8BIT); 
    gBufNowPlaying ^= 1;
    outp(PIC_MODE, PIC_EOI);
    if (gSecondToLastBufferPlayed) gLastBufferDonePlaying = TRUE;
    if (gEndOfFile) gSecondToLastBufferPlayed = TRUE;
}

char InitDMADSP(unsigned long BufPhysAddr, int DMAChan8Bit, int DMAChan16Bit) {
    int  DMAAddr, DMACount, DMAPage, Offset, Page, Temp;
    if (wavehdr.bits_per_sample == 16) {
        if (DSP_Ver < 4) return FAIL;
        g16BitDMA = TRUE;
        switch(DMAChan16Bit) {
            case 5: DMAAddr = DMA5_ADDR; DMACount = DMA5_COUNT; DMAPage = DMA5_PAGE; break;
            case 6: DMAAddr = DMA6_ADDR; DMACount = DMA6_COUNT; DMAPage = DMA6_PAGE; break;
            case 7: DMAAddr = DMA7_ADDR; DMACount = DMA7_COUNT; DMAPage = DMA7_PAGE; break;
            default: return(FAIL);
        }
        DMAChan16Bit -= 4; 
    } else {
        g16BitDMA = FALSE;
        switch(DMAChan8Bit) {
            case 0: DMAAddr = DMA0_ADDR; DMACount = DMA0_COUNT; DMAPage = DMA0_PAGE; break;
            case 1: DMAAddr = DMA1_ADDR; DMACount = DMA1_COUNT; DMAPage = DMA1_PAGE; break;
            case 3: DMAAddr = DMA3_ADDR; DMACount = DMA3_COUNT; DMAPage = DMA3_PAGE; break;
            default: return(FAIL);
        }
    }
    Page   = (int) (BufPhysAddr >> 16);
    Offset = (int) (BufPhysAddr & 0xFFFF);
    if (!g16BitDMA) {
        outp(DMA8_MASK_REG, DMAChan8Bit | 4);
        outp(DMA8_FF_REG,   0);
        outp(DMA8_MODE_REG, DMAChan8Bit | 0x58);
        outp(DMACount, (DMA_BUF_SIZE - 1) & 0xFF);
        outp(DMACount, (DMA_BUF_SIZE - 1) >> 8);
        outp(DMAPage, Page);
        outp(DMAAddr, Offset & 0xFF);
        outp(DMAAddr, Offset >> 8);
        outp(DMA8_MASK_REG, DMAChan8Bit); 
    } else {
        Temp = Page & 0x0001;
        Temp <<= 15;
        Offset >>= 1;
        Offset &= 0x7FFF;
        Offset |= Temp;
        Page >>= 1; 
        outp(DMA16_MASK_REG, DMAChan16Bit | 4);
        outp(DMA16_FF_REG,   0);
        outp(DMA16_MODE_REG, DMAChan16Bit | 0x58);
        outp(DMACount, (DMA_BUF_SIZE/2 - 1) & 0xFF);
        outp(DMACount, (DMA_BUF_SIZE/2 - 1) >> 8);
        outp(DMAPage, (int)(BufPhysAddr >> 16));
        outp(DMAAddr, Offset & 0xFF);
        outp(DMAAddr, Offset >> 8);
        outp(DMA16_MASK_REG, DMAChan16Bit); 
    }
    DSPOut(Base, DSP_CMD_SPKR_ON);
    return(SUCCESS);
}

unsigned long AllocateDMABuffer(unsigned char **DMABuffer) {
    unsigned char  BufferNotAllocated = TRUE, Done = FALSE, *PtrAllocated[100];
    int i, Index = 0;
    unsigned long  PhysAddress;
    do {
        *DMABuffer = (unsigned char *) malloc(DMA_BUF_SIZE);
        if (*DMABuffer != NULL) {
            PtrAllocated[Index] = *DMABuffer;
            Index++;
            PhysAddress = OnSamePage(*DMABuffer);
            if (PhysAddress != FAIL) {
                BufferNotAllocated = FALSE;
                Done = TRUE;
            }
        } else Done = TRUE;
    } while (!Done);
    if (BufferNotAllocated) {
        Index++;
        PhysAddress = FAIL;
    }
    for (i= 0; i < Index - 1; i++) free(PtrAllocated[i]);
    return(PhysAddress);
}

unsigned long OnSamePage(unsigned char *DMABuffer) {
    unsigned long BegBuffer, EndBuffer, PhysAddress;
    BegBuffer = ((unsigned long) (FP_SEG(DMABuffer)) << 4) + (unsigned long) FP_OFF(DMABuffer);
    EndBuffer = BegBuffer + DMA_BUF_SIZE - 1;
    PhysAddress = BegBuffer;
    BegBuffer >>= 16;
    EndBuffer >>= 16;
    if (BegBuffer == EndBuffer) return(PhysAddress);
    return(FAIL);
}

char GetBlasterEnv(int *DMAChan8Bit, int *DMAChan16Bit, int *IRQNumber) {
    char  Buffer[5], *EnvString;
    int   digit, i, multiplier;
    char  IOPortNotFound = TRUE;
    EnvString = getenv("BLASTER");
    if (EnvString == NULL) return(FAIL);
    *DMAChan8Bit = 1;
    *DMAChan16Bit = 5;
    *IRQNumber = 7;
    do {
        switch(*EnvString) {
            case 'A': case 'a': 
                EnvString++;
                for (i = 0; i < 3; i++) { Buffer[i] = *EnvString; EnvString++; }
                multiplier = 1; Base = 0;
                for (i -= 1; i >= 0; i--) {
                    if (Buffer[i] >= '0' && Buffer[i] <= '9') digit = Buffer[i] - '0';
                    else if (Buffer[i] >= 'A' && Buffer[i] <= 'F') digit = Buffer[i] - 'A' + 10;
                    else if (Buffer[i] >= 'a' && Buffer[i] <= 'f') digit = Buffer[i] - 'a' + 10;
                    Base = Base + digit * multiplier;
                    multiplier *= 16;
                }
                IOPortNotFound = FALSE;
                break;
            case 'D': case 'd': 
                EnvString++;
                Buffer[0] = *EnvString; EnvString++;
                if (*EnvString >= '0' && *EnvString <= '9') {
                     Buffer[1] = *EnvString; Buffer[2] = 0; EnvString++;
                } else Buffer[1] = 0;
                *DMAChan8Bit = atoi(Buffer);
                break;
            case 'H': case 'h': 
                EnvString++;
                Buffer[0] = *EnvString; EnvString++;
                if (*EnvString >= '0' && *EnvString <= '9') {
                     Buffer[1] = *EnvString; Buffer[2] = 0; EnvString++;
                } else Buffer[1] = 0;
                *DMAChan16Bit = atoi(Buffer);
                break;
            case 'I': case 'i': 
                EnvString++;
                Buffer[0] = *EnvString; EnvString++;
                if (*EnvString >= '0' && *EnvString <= '9') {
                    Buffer[1] = *EnvString; Buffer[2] = 0; EnvString++;
                } else Buffer[1] = 0;
                *IRQNumber = atoi(Buffer);
                break;
            default: EnvString++; break;
        }
    } while (*EnvString != 0);
    if (IOPortNotFound) return(FAIL);
    return(SUCCESS);
}

void ServiceAudio() {
    if (!gEndOfFile) {
        if (gBufNowPlaying != BufToFill) {
             FillHalfOfBuffer(&BufToFill, FileToPlay, DMABuffer);
        }
    }
}

unsigned long GetAudioTimeMS() {
    unsigned long bytesPlayed;
    unsigned long bytesPerSec;
    bytesPerSec = wavehdr.samples_per_sec * wavehdr.channel * (wavehdr.bits_per_sample / 8);
    if (bytesPerSec == 0) return 0;
    if (gTotalBytesRead < DMA_BUF_SIZE) return 0;
    bytesPlayed = gTotalBytesRead - DMA_BUF_SIZE;
    unsigned long calculatedTime = (unsigned long)( (double)bytesPlayed * 1000.0 / (double)bytesPerSec );
	#define LATENCY_OFFSET 1300
    if (calculatedTime < LATENCY_OFFSET) return 0;
    return calculatedTime - LATENCY_OFFSET;
}

void DrawVisualizer(void) {
    int x, y;
    int center_y = ImgTop + ((ImgBottom - ImgTop) / 2); 
    int half_height = 40;
    unsigned char *src = DMABuffer;
    int offset = (BufToFill ^ 1) * (DMA_BUF_SIZE / 2);
    int step = 4; 
    int index_step = ((DMA_BUF_SIZE / 2) / (getmaxx() / step));
    int was_inside = 0;
    int is_inside = 0;
    
    if (index_step < 1) index_step = 1;
    
    setcolor(0);
    moveto(0, OldY[0]);
    was_inside = 0;
    for(x = step; x < getmaxx(); x += step) {
        is_inside = (x >= ImgLeft && x <= ImgRight && OldY[x] >= ImgTop && OldY[x] <= ImgBottom);
        if (is_inside) {
            moveto(x, OldY[x]);
            was_inside = 1;
        } else {
            if (was_inside) {
                moveto(x, OldY[x]);
                was_inside = 0;
            } else {
                lineto(x, OldY[x]);
            }
        }
    }
    
    for(x = 0; x < getmaxx(); x += step) {
        int idx = offset + ((x / step) * index_step);
        int val = 0;
        if (g16BitDMA) {
            short *s = (short*)&src[idx];
            val = *s;
            y = center_y + (int)((long)val * half_height / 32768);
        } else {
            val = src[idx];
            y = center_y + ((val - 128) * half_height / 128);
        }
        OldY[x] = y;
    }
    
    setcolor(255);
    moveto(0, OldY[0]);
    was_inside = 0;
    for(x = step; x < getmaxx(); x += step) {
        is_inside = (x >= ImgLeft && x <= ImgRight && OldY[x] >= ImgTop && OldY[x] <= ImgBottom);
        if (is_inside) {
            moveto(x, OldY[x]);
            was_inside = 1;
        } else {
            if (was_inside) {
                moveto(x, OldY[x]);
                was_inside = 0;
            } else {
                lineto(x, OldY[x]);
            }
        }
    }
}

void UpdateTimer(void) {
    unsigned long currentMS = GetAudioTimeMS();
    int currentTotalSec = currentMS / 1000;
    
    int barWidth, barHeight, barX, barY, fillW;
    float progress;

    if (currentTotalSec == gLastDisplayedSec) return;
    gLastDisplayedSec = currentTotalSec;

    // --- 1. DRAW TIMER TEXT ---
    int cMin = currentTotalSec / 60;
    int cSec = currentTotalSec % 60;
    int tMin = gTotalSeconds / 60;
    int tSec = gTotalSeconds % 60;

    char buf[40];
    sprintf(buf, "%d:%02d / %d:%02d", cMin, cSec, tMin, tSec);
    
    int tx = getmaxx() / 2;
    int ty = 385; 

    setfillstyle(SOLID_FILL, 0);
    bar(tx - 75, ty, tx + 75, ty + 15);

    setcolor(255); 
    settextstyle(DEFAULT_FONT, HORIZ_DIR, 1);
    settextjustify(CENTER_TEXT, TOP_TEXT);
    outtextxy(tx, ty, buf);
    settextstyle(TRIPLEX_FONT, HORIZ_DIR, 4);

    // --- 2. DRAW PROGRESS BAR ---
    barWidth = 300;
    barHeight = 4;
    barX = tx - (barWidth / 2);
    barY = ty + 20; 

    progress = 0.0;
    if (gTotalSeconds > 0) {
        progress = (float)currentTotalSec / (float)gTotalSeconds;
    }
    if (progress > 1.0) progress = 1.0;
    
    fillW = (int)(progress * barWidth);

    // Clear the bar background (Black)
    setfillstyle(SOLID_FILL, 0);
    bar(barX, barY, barX + barWidth, barY + barHeight);

    // Draw the border (Dark Gray)
    setcolor(8); 
    rectangle(barX - 1, barY - 1, barX + barWidth + 1, barY + barHeight + 1);

    // Draw the filled progress (White)
    if (fillW > 0) {
        setfillstyle(SOLID_FILL, 255);
        bar(barX, barY, barX + fillW, barY + barHeight);
    }
}

void Shutdown(void) {
    if (g16BitDMA) {
        DSPOut(Base, DSP_CMD_PAUSE_16BIT);
        DSPOut(Base, DSP_CMD_EXIT_AUTO_16);
    } else {
        DSPOut(Base, DSP_CMD_PAUSE_8BIT);
        DSPOut(Base, DSP_CMD_EXIT_AUTO_8);
    }
    DSPOut(Base, DSP_CMD_SPKR_OFF);

    outp(PIC_MASK, MaskSave);
    setvect(IRQNumber + 8, IRQSave);

    if (DMABuffer) free(DMABuffer);
    if (FileToPlay) fclose(FileToPlay);

    closegraph();
    printf("Playback Stopped by User.\n");
    exit(0);
}

void SmartDelay(unsigned long ms) {
    gTargetTime += ms;
    while (GetAudioTimeMS() < gTargetTime && !gLastBufferDonePlaying) {
        if (kbhit()) {
            if (getch() == 27) {
                Shutdown();
            }
        }
        DrawVisualizer();
        UpdateTimer();
        ServiceAudio();
        if (gEndOfFile && gLastBufferDonePlaying) break;
    }
}

int huge DetectVGA256() {
    return SVGA1024x768x256;
}

void SetDAC(int index, unsigned char r, unsigned char g, unsigned char b) {
    outportb(0x3C8, index);
    outportb(0x3C9, r);
    outportb(0x3C9, g);
    outportb(0x3C9, b);
}

void LoadBMP(char *filename, int x_offset, int y_offset) {
    FILE *fp;
    Header h;
    InfoHeader info;
    unsigned char *paletteData;
    unsigned char *rowBuffer;
    int i, j;
    long padding;
    fp = fopen(filename, "rb");
    if (!fp) return; 
    fread(h.type, 2, 1, fp);
    fread(&h.size, 4, 1, fp);
    fread(&h.reserved1, 2, 1, fp);
    fread(&h.reserved2, 2, 1, fp);
    fread(&h.offset, 4, 1, fp);
    if (h.type[0] != 'B' || h.type[1] != 'M') { fclose(fp); return; }
    fread(&info, 40, 1, fp);
    if (info.bitCount != 8) { fclose(fp); return; }
    
    ImgLeft = x_offset - 2;
    ImgRight = x_offset + info.width + 2;
    ImgTop = y_offset - 2;
    ImgBottom = y_offset + info.height + 2;

    paletteData = (unsigned char *)malloc(256 * 4);
    fread(paletteData, 256 * 4, 1, fp);
    for (i = 0; i < 256; i++) {
        unsigned char b = paletteData[i * 4] >> 2;
        unsigned char g = paletteData[i * 4 + 1] >> 2;
        unsigned char r = paletteData[i * 4 + 2] >> 2;
        SetDAC(i, r, g, b);
    }
    free(paletteData);
    fseek(fp, h.offset, SEEK_SET);
    padding = (4 - (info.width % 4)) % 4;
    rowBuffer = (unsigned char *)malloc(info.width);
    for (i = info.height - 1; i >= 0; i--) {
        fread(rowBuffer, info.width, 1, fp);
        for (j = 0; j < info.width; j++) {
            if (j + x_offset < getmaxx() && i + y_offset < getmaxy()) {
                putpixel(j + x_offset, i + y_offset, rowBuffer[j]);
            }
        }
        if (padding > 0) fseek(fp, padding, SEEK_CUR);
    }
    free(rowBuffer);
    fclose(fp);
}

void UpdateLyrics(int x, int y, char *text) {
    setfillstyle(SOLID_FILL, 0);
    bar(0, y - 40, getmaxx(), getmaxy()); 
    setcolor(255);
    outtextxy(x, y, text);
}

void main() {
    int DMAChan8Bit, DMAChan16Bit, IRQMask;
    unsigned long BufPhysAddr;
    int gdriver, gmode, errorcode;
    int midx, midy;
    int i;

    for(i=0; i<2048; i++) OldY[i] = 0;

    clrscr();
    printf("Initializing Audio System...\n");
    if ((FileToPlay = fopen("C:\\TURBOC3\\BIN\\ABTYOUPR\\ABOUTYOU.WAV", "rb")) == NULL) {
        printf("Error: abtyou.WAV not found.\n");
        getch();
        exit(1);
    }
    if(Chk_hdr(FileToPlay)) { 
        printf("Fatal Error: Invalid WAV header.\n");
        fclose(FileToPlay);
        getch();
        exit(1); 
    }
    Mode = (wavehdr.channel == 1) ? MONO : STEREO;
    if (GetBlasterEnv(&DMAChan8Bit, &DMAChan16Bit, &IRQNumber) == FAIL) {
        printf("Error: BLASTER environment variable not set.\n");
        fclose(FileToPlay);
        getch();
        exit(1);
    }
    if(ResetDSP(Base) == FAIL) {
        printf("Error: Could not reset DSP (Port %x).\n", Base);
        fclose(FileToPlay);
        getch();
        exit(1);
    }
    if (wavehdr.bits_per_sample == 16 && DSP_Ver < 4) {
        printf("Error: 16-bit WAV requires SB16 (DSP v4+). Detected v%d.\n", DSP_Ver);
        fclose(FileToPlay);
        getch();
        exit(1);
    }
    BufPhysAddr = AllocateDMABuffer(&DMABuffer);
    if (BufPhysAddr == FAIL) { 
        printf("Error: Failed to allocate DMA buffer.\n");
        fclose(FileToPlay);
        getch();
        exit(1); 
    }
    IRQSave = getvect(IRQNumber + 8);
    setvect(IRQNumber + 8, (void interrupt (*)(...))DMAOutputISR);
    MaskSave = inp(PIC_MASK);
    IRQMask = (1 << IRQNumber);
    outp(PIC_MASK, (MaskSave & ~IRQMask));
    InitDMADSP(BufPhysAddr, DMAChan8Bit, DMAChan16Bit);
    SetMixer();
    BufToFill = 0;
    gEndOfFile = FALSE;
    gBufNowPlaying = 0;
    gLastBufferDonePlaying = FALSE;
    gSecondToLastBufferPlayed = FALSE;
    gNoOfBytesLeftInFile = wavehdr.data_len;
    if (wavehdr.avg_bytes_per_sec > 0) {
        gTotalSeconds = wavehdr.data_len / wavehdr.avg_bytes_per_sec;
    }
    unsigned int BytesLeft = FillHalfOfBuffer(&BufToFill, FileToPlay, DMABuffer);
    if (wavehdr.data_len < DMA_BUF_SIZE / 2) 
        Play(BytesLeft, SINGLE_CYCLE);
    else {
        Play(BytesLeft, AUTO_INIT);
        FillHalfOfBuffer(&BufToFill, FileToPlay, DMABuffer); 
    }
    gdriver = installuserdriver("SVGA256", DetectVGA256);
    gmode = 6; 
    initgraph(&gdriver, &gmode, "C:\\TURBOC3\\BGI");
    errorcode = graphresult();
    if (errorcode != grOk) {
        if (g16BitDMA) DSPOut(Base, DSP_CMD_EXIT_AUTO_16);
        else DSPOut(Base, DSP_CMD_EXIT_AUTO_8);
        DSPOut(Base, DSP_CMD_SPKR_OFF);
        outp(PIC_MASK, MaskSave);
        setvect(IRQNumber + 8, IRQSave);
        printf("Graphics Error: %s\n", grapherrormsg(errorcode));
        getch();
        exit(1);
    }
    midx = getmaxx() / 2; 
    midy = getmaxy() / 2;
    for(i=0; i<getmaxx(); i++) OldY[i] = midy + 100;
    
    LoadBMP("C:\\TURBOC3\\BIN\\\\ABTYOUPR\\ABOUTYOU.BMP", midx - 127, 40);
    setcolor(255);
    settextstyle(TRIPLEX_FONT, HORIZ_DIR, 4); 
    settextjustify(CENTER_TEXT, CENTER_TEXT);
	outtextxy(midx, 325, "About You");
    settextstyle(SMALL_FONT, HORIZ_DIR, 6);
    outtextxy(midx, 355, "The 1975");
    settextstyle(TRIPLEX_FONT, HORIZ_DIR, 4); 

    UpdateLyrics(midx, midy + 200, "..."); SmartDelay(43470);
    UpdateLyrics(midx, midy + 200, "I... Know a place"); SmartDelay(9680);
    UpdateLyrics(midx, midy + 200, "It's somewhere I go when I need to remember your face."); SmartDelay(9630);
    UpdateLyrics(midx, midy + 200, "We get married... in our heads"); SmartDelay(10610);
    UpdateLyrics(midx, midy + 200, "Something to do while we try to recall how we met"); SmartDelay(9440);
    UpdateLyrics(midx, midy + 200, "Do you think I have forgotten?"); SmartDelay(5010);
    outtextxy(midx, midy + 250, "Do you think I have forgotten?"); SmartDelay(4900);
    UpdateLyrics(midx, midy + 200, "Do you think I have forgotten..."); SmartDelay(5200);
    outtextxy(midx, midy + 250, "About You?"); SmartDelay(4800);
    UpdateLyrics(midx, midy + 200, "You and I"); SmartDelay(1400);
    outtextxy(midx, midy + 350, "Don't let go..."); SmartDelay(3450);
    outtextxy(midx, midy + 250, "We're alive"); SmartDelay(1700);
    outtextxy(midx, midy + 400, "Don't let go..."); SmartDelay(3620);
    UpdateLyrics(midx, midy + 200, "With nothing to do"); outtextxy(midx, midy + 250, "I could lay and just look in your eyes"); SmartDelay(10370);
    UpdateLyrics(midx, midy + 200, "Wait..."); SmartDelay(1380);
    outtextxy(midx, midy + 350, "Don't let go..."); SmartDelay(3320);
    outtextxy(midx, midy + 250, "and pretend..."); SmartDelay(1430);
    outtextxy(midx, midy + 400, "Don't let go..."); SmartDelay(3900);
    UpdateLyrics(midx, midy + 200, "Hold on and hope that"); outtextxy(midx, midy + 250, "we'll find our way back in the end"); outtextxy(midx, midy + 350, "Hold on and hope that"); outtextxy(midx, midy + 400, "we'll find our way back in the end"); SmartDelay(6520);
    UpdateLyrics(midx, midy + 200, "Hold on and hope that"); outtextxy(midx, midy + 250, "we'll find our way back in the end"); outtextxy(midx, midy + 350, "In the end..."); SmartDelay(2920);
    UpdateLyrics(midx, midy + 200, "Do you think I have forgotten?"); SmartDelay(4880);
    outtextxy(midx, midy + 250, "Do you think I have forgotten?"); SmartDelay(4940);
    UpdateLyrics(midx, midy + 200, "Do you think I have forgotten..."); SmartDelay(4990);
    outtextxy(midx, midy + 250, "About You?"); SmartDelay(5160);
    UpdateLyrics(midx, midy + 200, "Do you think I have forgotten?"); SmartDelay(4980);
    outtextxy(midx, midy + 250, "Do you think I have forgotten?"); SmartDelay(4890);
    UpdateLyrics(midx, midy + 200, "Do you think I have forgotten..."); SmartDelay(4990);
    outtextxy(midx, midy + 250, "About You?"); SmartDelay(5490);
    UpdateLyrics(midx, midy + 200, "..."); outtextxy(midx, midy + 350, "There was something about you"); outtextxy(midx, midy + 400, "that now I can't remember"); SmartDelay(4910);
    UpdateLyrics(midx, midy + 200, "..."); outtextxy(midx, midy + 350, "It's the same damn thing"); outtextxy(midx, midy + 400, "that made my heart surrender"); SmartDelay(5000);
    UpdateLyrics(midx, midy + 200, "..."); outtextxy(midx, midy + 350, "And I'll miss you on a train"); SmartDelay(2470);
    outtextxy(midx, midy + 400, "I'll miss you in the morning"); SmartDelay(2520);
    UpdateLyrics(midx, midy + 200, "..."); outtextxy(midx, midy + 350, "I never know what to think about"); SmartDelay(4330);
    UpdateLyrics(midx, midy + 200, "I think about you"); SmartDelay(2700);
    outtextxy(midx, midy + 350, "Don't let go..."); SmartDelay(2700);
    outtextxy(midx, midy + 250, "About You"); SmartDelay(1700);
    outtextxy(midx, midy + 400, "Don't let go..."); SmartDelay(3310);
    UpdateLyrics(midx, midy + 200, "Do you think I have forgotten..."); SmartDelay(5100);
    outtextxy(midx, midy + 250, "About you?"); SmartDelay(1600);
    outtextxy(midx, midy + 350, "Don't let go..."); SmartDelay(3230);
    UpdateLyrics(midx, midy + 200, "About You..."); SmartDelay(5130);
    outtextxy(midx, midy + 250, "About You..."); SmartDelay(4920);
    UpdateLyrics(midx, midy + 200, "Do you think I have forgotten..."); SmartDelay(5200);
    outtextxy(midx, midy + 250, "About you?"); SmartDelay(1400);
    outtextxy(midx, midy + 350, "Don't let go..."); SmartDelay(5960);
    UpdateLyrics(midx, midy + 200, "..."); SmartDelay(79220);

	if (g16BitDMA) {
		DSPOut(Base, DSP_CMD_PAUSE_16BIT);
        DSPOut(Base, DSP_CMD_EXIT_AUTO_16);
    } else {
        DSPOut(Base, DSP_CMD_PAUSE_8BIT);
        DSPOut(Base, DSP_CMD_EXIT_AUTO_8);
    }
    DSPOut(Base, DSP_CMD_SPKR_OFF);
    outp(PIC_MASK, MaskSave);
    setvect(IRQNumber + 8, IRQSave);
    free(DMABuffer);
    fclose(FileToPlay);
    closegraph();
    printf("Playback Stopped.\n");
}
