#include <msp430.h>

/* --- Pin Definitions --- */
#define ALARM_LED   BIT0    // P1.0: Onboard Red LED (Alarm / Heartbeat)
#define RXD         BIT1    // P1.1: Hardware UART RXD (ESP8266 TX)
#define TXD         BIT2    // P1.2: Hardware UART TXD (ESP8266 RX)
#define PWM_PIN     BIT6    // P1.6: Timer_A TA0.1 1 kHz PWM (DRI0044 PWM1)
#define DIR_PIN     BIT0    // P2.0: Motor Direction (DRI0044 DIR1)
#define I2C_SCL     BIT1    // P2.1: Software I2C SCL (SSD1306 OLED)
#define I2C_SDA     BIT2    // P2.2: Software I2C SDA (SSD1306 OLED)
#define OLED_ADDR   0x78    // 8-bit I2C write address (0x3C << 1)

/* --- Wi-Fi & ThingSpeak Configuration --- */
#define WIFI_SSID   "YOUR_WIFI_SSID"
#define WIFI_PASS   "YOUR_WIFI_PASSWORD"
#define TS_API_KEY  "YOUR_THINGSPEAK_KEY"

/* --- Function Prototypes --- */
void Init_UART(void);
void Init_Motor_PWM(void);
unsigned int Read_ADC(unsigned int canal);
int Temperature_value(unsigned int ADC_Value);
int Humidity_value(unsigned int ADC_Value);
void SendData(const char *dat);
void UART_OutUDec(unsigned int n);
void Delay_ms(unsigned int ms);

/* Software I2C & SSD1306 OLED Prototypes */
void I2C_Init(void);
void I2C_Start(void);
void I2C_Stop(void);
void I2C_WriteByte(unsigned char data);
void OLED_Cmd(unsigned char cmd);
void OLED_Init(void);
void OLED_Clear(void);
void OLED_SetCursor(unsigned char page, unsigned char col);
void OLED_PrintChar(char c);
void OLED_PrintStr(const char *s);
void OLED_PrintNum(int num);
void OLED_Update(int tmp, int hum, unsigned int leak, int pwm, const char *st);

/* ESP8266 & Integer String Helpers (No sprintf) */
unsigned int IntToStr(int val, char *buf);
unsigned int AppendStr(char *dest, unsigned int pos, const char *src);
unsigned int AppendInt(char *dest, unsigned int pos, int val);
void ESP8266_Init(void);
void ESP8266_SendThingSpeak(int tmp, int hum, unsigned int leak, int pwm);

const char CRLF[] = { 0x0D, 0x0A, 0x00 };

/* Minimal 5x7 column glyph lookup stored in Flash */
static void Get_Glyph5x7(char c, unsigned char g[5])
{
    g[0] = g[1] = g[2] = g[3] = g[4] = 0x00;
    switch (c)
    {
        case '0': g[0]=0x3E; g[1]=0x41; g[2]=0x41; g[3]=0x41; g[4]=0x3E; break;
        case '1': g[0]=0x00; g[1]=0x44; g[2]=0x7F; g[3]=0x40; g[4]=0x00; break;
        case '2': g[0]=0x62; g[1]=0x51; g[2]=0x49; g[3]=0x49; g[4]=0x46; break;
        case '3': g[0]=0x22; g[1]=0x41; g[2]=0x49; g[3]=0x49; g[4]=0x36; break;
        case '4': g[0]=0x1F; g[1]=0x10; g[2]=0x10; g[3]=0x7F; g[4]=0x10; break;
        case '5': g[0]=0x2F; g[1]=0x49; g[2]=0x49; g[3]=0x49; g[4]=0x31; break;
        case '6': g[0]=0x3E; g[1]=0x49; g[2]=0x49; g[3]=0x49; g[4]=0x32; break;
        case '7': g[0]=0x01; g[1]=0x01; g[2]=0x71; g[3]=0x09; g[4]=0x07; break;
        case '8': g[0]=0x36; g[1]=0x49; g[2]=0x49; g[3]=0x49; g[4]=0x36; break;
        case '9': g[0]=0x26; g[1]=0x49; g[2]=0x49; g[3]=0x49; g[4]=0x3E; break;
        case '-': g[0]=0x08; g[1]=0x08; g[2]=0x08; g[3]=0x08; g[4]=0x08; break;
        case ':': g[0]=0x00; g[1]=0x24; g[2]=0x24; g[3]=0x00; g[4]=0x00; break;
        case '%': g[0]=0x63; g[1]=0x13; g[2]=0x08; g[3]=0x64; g[4]=0x63; break;
        case 'A': g[0]=0x7C; g[1]=0x12; g[2]=0x11; g[3]=0x12; g[4]=0x7C; break;
        case 'C': g[0]=0x3E; g[1]=0x41; g[2]=0x41; g[3]=0x41; g[4]=0x22; break;
        case 'D': g[0]=0x7F; g[1]=0x41; g[2]=0x41; g[3]=0x22; g[4]=0x1C; break;
        case 'E': g[0]=0x7F; g[1]=0x49; g[2]=0x49; g[3]=0x49; g[4]=0x41; break;
        case 'G': g[0]=0x3E; g[1]=0x41; g[2]=0x49; g[3]=0x49; g[4]=0x7A; break;
        case 'H': g[0]=0x7F; g[1]=0x08; g[2]=0x08; g[3]=0x08; g[4]=0x7F; break;
        case 'I': g[0]=0x00; g[1]=0x41; g[2]=0x7F; g[3]=0x41; g[4]=0x00; break;
        case 'K': g[0]=0x7F; g[1]=0x08; g[2]=0x14; g[3]=0x22; g[4]=0x41; break;
        case 'L': g[0]=0x7F; g[1]=0x40; g[2]=0x40; g[3]=0x40; g[4]=0x40; break;
        case 'M': g[0]=0x7F; g[1]=0x02; g[2]=0x0C; g[3]=0x02; g[4]=0x7F; break;
        case 'N': g[0]=0x7F; g[1]=0x04; g[2]=0x08; g[3]=0x10; g[4]=0x7F; break;
        case 'O': g[0]=0x3E; g[1]=0x41; g[2]=0x41; g[3]=0x41; g[4]=0x3E; break;
        case 'P': g[0]=0x7F; g[1]=0x09; g[2]=0x09; g[3]=0x09; g[4]=0x06; break;
        case 'R': g[0]=0x7F; g[1]=0x09; g[2]=0x19; g[3]=0x29; g[4]=0x46; break;
        case 'S': g[0]=0x26; g[1]=0x49; g[2]=0x49; g[3]=0x49; g[4]=0x32; break;
        case 'T': g[0]=0x01; g[1]=0x01; g[2]=0x7F; g[3]=0x01; g[4]=0x01; break;
        case 'U': g[0]=0x3F; g[1]=0x40; g[2]=0x40; g[3]=0x40; g[4]=0x3F; break;
        case 'W': g[0]=0x3F; g[1]=0x40; g[2]=0x30; g[3]=0x40; g[4]=0x3F; break;
        case 'Y': g[0]=0x07; g[1]=0x08; g[2]=0x70; g[3]=0x08; g[4]=0x07; break;
        default:  break;
    }
}

int main(void)
{
    unsigned int upload_cnt = 0;
    unsigned int upload_limit = 15;
    int pwm_pct = 0;
    const char *status_msg = "NORMAL OK";

    // 1. Stop Watchdog Timer
    WDTCTL = WDTPW + WDTHOLD;

    // 2. Load 1 MHz factory DCO calibration
    if (CALBC1_1MHZ == 0xFF)
    {
        while (1)
            ;
    }
    DCOCTL = 0;
    BCSCTL1 = CALBC1_1MHZ;
    DCOCTL = CALDCO_1MHZ;

    // 3. Configure Alarm LED (P1.0)
    P1DIR |= ALARM_LED;
    P1OUT &= ~ALARM_LED;

    // 4. Initialize Peripherals
    Init_UART();
    Init_Motor_PWM();
    I2C_Init();
    OLED_Init();
    ESP8266_Init();

    while (1)
    {
        // Sample sensors sequentially on P1.3, P1.4, and P1.5
        unsigned int adc_temp = Read_ADC(3);
        int tmp = Temperature_value(adc_temp);

        unsigned int adc_hum = Read_ADC(4);
        int hum_pct = Humidity_value(adc_hum);

        unsigned int adc_leak = Read_ADC(5); // 0 when dry, >150 when wet

        // PRIORITY 1: Direct Water Leak Emergency Shutoff
        if (adc_leak > 150)
        {
            TACCR1 = 0;
            pwm_pct = 0;
            P1OUT |= ALARM_LED;
            status_msg = "WATER LEAK STOP";
            upload_limit = 5;    // Faster 5 s reporting on water leak
        }
        // PRIORITY 2: High Humidity Condensation Shutoff
        else if (hum_pct >= 80)
        {
            TACCR1 = 0;
            pwm_pct = 0;
            P1OUT |= ALARM_LED;
            status_msg = "HIGH HUMIDITY";
            upload_limit = 15;
        }
        // NORMAL OPERATION: Four-Stage Thermal PWM Control
        else
        {
            P1OUT |= ALARM_LED;
            __delay_cycles(50000);
            P1OUT &= ~ALARM_LED;
            status_msg = "NORMAL OK";
            upload_limit = 15;

            if (tmp < 20)
            {
                TACCR1 = 0;
                pwm_pct = 0;
            }
            else if (tmp < 25)
            {
                TACCR1 = 200;    // 20% Duty Cycle
                pwm_pct = 20;
            }
            else if (tmp < 30)
            {
                TACCR1 = 500;    // 50% Duty Cycle
                pwm_pct = 50;
            }
            else
            {
                TACCR1 = 1000;   // 100% Duty Cycle
                pwm_pct = 100;
            }
        }

        // Refresh local SSD1306 OLED screen every second
        OLED_Update(tmp, hum_pct, adc_leak, pwm_pct, status_msg);

        // Push telemetry to ThingSpeak (every 15 s normal, 5 s on leak)
        upload_cnt++;
        if (upload_cnt >= upload_limit)
        {
            ESP8266_SendThingSpeak(tmp, hum_pct, adc_leak, pwm_pct);
            upload_cnt = 0;
        }

        __delay_cycles(950000);  // ~1 second loop cycle
    }
}

/* --- Core Hardware Initialization & ADC Routines --- */
void Init_UART(void)
{
    UCA0CTL1 = UCSWRST;
    P1SEL |= RXD + TXD;
    P1SEL2 |= RXD + TXD;
    UCA0CTL1 |= UCSSEL_2;        // SMCLK = 1 MHz
    UCA0BR0 = 104;               // 1 MHz / 9600 baud = 104
    UCA0BR1 = 0x00;
    UCA0MCTL = UCBRS0;           // Modulation UCBRSx = 1
    UCA0CTL1 &= ~UCSWRST;
}

void Init_Motor_PWM(void)
{
    P2DIR |= DIR_PIN;            // P2.0 HIGH (fixed forward direction)
    P2OUT |= DIR_PIN;            // P2.1 & P2.2 reserved for OLED I2C

    P1DIR |= PWM_PIN;
    P1SEL |= PWM_PIN;            // P1.6 mapped to Timer_A TA0.1
    P1SEL2 &= ~PWM_PIN;

    TACCR0 = 1000 - 1;           // 1 kHz PWM period at 1 MHz SMCLK
    TACCR1 = 0;                  // Start pump OFF
    TACCTL1 = OUTMOD_7;
    TACTL = TASSEL_2 + MC_1;
}

unsigned int Read_ADC(unsigned int canal)
{
    ADC10CTL0 &= ~ENC;
    if (canal == 3)
    {
        ADC10CTL1 = INCH_3 + ADC10SSEL_3;
        ADC10AE0 = BIT3;
    }
    else if (canal == 4)
    {
        ADC10CTL1 = INCH_4 + ADC10SSEL_3;
        ADC10AE0 = BIT4;
    }
    else if (canal == 5)
    {
        ADC10CTL1 = INCH_5 + ADC10SSEL_3;
        ADC10AE0 = BIT5;
    }
    ADC10CTL0 = SREF_0 + ADC10SHT_2 + ADC10ON + ENC; // 16-cycle S&H
    ADC10CTL0 |= ADC10SC;
    while (ADC10CTL1 & ADC10BUSY)
        ;
    return ADC10MEM;
}

int Temperature_value(unsigned int ADC_Value)
{
    long Vout = ((long) ADC_Value * 3300L) / 1023L;
    long tmp = (Vout - 500L) / 10L;
    if (tmp < 0) tmp = 0;
    return (int) tmp;
}

int Humidity_value(unsigned int ADC_Value)
{
    long rh = (((long) ADC_Value - 155L) * 10L) / 65L;
    if (rh < 0) rh = 0;
    if (rh > 100) rh = 100;
    return (int) rh;
}

void SendData(const char *dat)
{
    unsigned int j = 0;
    while (dat[j] != 0x00)
    {
        while (!(IFG2 & UCA0TXIFG))
            ;
        UCA0TXBUF = dat[j++];
    }
}

void UART_OutUDec(unsigned int n)
{
    if (n >= 10)
    {
        UART_OutUDec(n / 10);
        n = n % 10;
    }
    while (!(IFG2 & UCA0TXIFG))
        ;
    UCA0TXBUF = (unsigned char)(n + 0x30);
}

void Delay_ms(unsigned int ms)
{
    while (ms--)
        __delay_cycles(1000);
}

/* --- Bit-Banged Software I2C & SSD1306 OLED Driver (P2.1/P2.2) --- */
void I2C_Init(void)
{
    P2DIR |= I2C_SCL + I2C_SDA;
    P2OUT |= I2C_SCL + I2C_SDA;
}

void I2C_Start(void)
{
    P2OUT |= I2C_SDA; P2OUT |= I2C_SCL; __delay_cycles(5);
    P2OUT &= ~I2C_SDA; __delay_cycles(5);
    P2OUT &= ~I2C_SCL;
}

void I2C_Stop(void)
{
    P2OUT &= ~I2C_SDA; P2OUT |= I2C_SCL; __delay_cycles(5);
    P2OUT |= I2C_SDA; __delay_cycles(5);
}

void I2C_WriteByte(unsigned char data)
{
    unsigned char i;
    for (i = 0; i < 8; i++)
    {
        if (data & 0x80) P2OUT |= I2C_SDA;
        else             P2OUT &= ~I2C_SDA;
        P2OUT |= I2C_SCL; __delay_cycles(4);
        P2OUT &= ~I2C_SCL;
        data <<= 1;
    }
    P2DIR &= ~I2C_SDA;           // Release SDA for ACK clock
    P2OUT |= I2C_SCL; __delay_cycles(4);
    P2OUT &= ~I2C_SCL;
    P2DIR |= I2C_SDA;
}

void OLED_Cmd(unsigned char cmd)
{
    I2C_Start();
    I2C_WriteByte(OLED_ADDR);
    I2C_WriteByte(0x00);         // Control byte: Command
    I2C_WriteByte(cmd);
    I2C_Stop();
}

void OLED_Init(void)
{
    Delay_ms(50);
    OLED_Cmd(0xAE); OLED_Cmd(0x20); OLED_Cmd(0x02); // Display OFF, Page mode
    OLED_Cmd(0x8D); OLED_Cmd(0x14);                 // Enable Charge Pump
    OLED_Cmd(0xA1); OLED_Cmd(0xC8);                 // Segment & COM remap
    OLED_Cmd(0xAF);                                 // Display ON
    OLED_Clear();
}

void OLED_SetCursor(unsigned char page, unsigned char col)
{
    OLED_Cmd(0xB0 + (page & 0x07));
    OLED_Cmd(0x00 + (col & 0x0F));
    OLED_Cmd(0x10 + ((col >> 4) & 0x0F));
}

void OLED_Clear(void)
{
    unsigned char p, c;
    for (p = 0; p < 8; p++)
    {
        OLED_SetCursor(p, 0);
        I2C_Start();
        I2C_WriteByte(OLED_ADDR);
        I2C_WriteByte(0x40);     // Control byte: Data stream
        for (c = 0; c < 128; c++) I2C_WriteByte(0x00);
        I2C_Stop();
    }
}

void OLED_PrintChar(char c)
{
    unsigned char i;
    unsigned char glyph[5];
    Get_Glyph5x7(c, glyph);

    I2C_Start();
    I2C_WriteByte(OLED_ADDR);
    I2C_WriteByte(0x40);
    for (i = 0; i < 5; i++) I2C_WriteByte(glyph[i]);
    I2C_WriteByte(0x00);         // 1-pixel character spacing
    I2C_Stop();
}

void OLED_PrintStr(const char *s)
{
    while (*s) OLED_PrintChar(*s++);
}

void OLED_PrintNum(int num)
{
    char buf[7];
    IntToStr(num, buf);
    OLED_PrintStr(buf);
}

void OLED_Update(int tmp, int hum, unsigned int leak, int pwm, const char *st)
{
    OLED_SetCursor(0, 0); OLED_PrintStr("RACK COOLING CTRL   ");
    OLED_SetCursor(2, 0); OLED_PrintStr("TEMP: "); OLED_PrintNum(tmp); OLED_PrintStr(" C    ");
    OLED_SetCursor(3, 0); OLED_PrintStr("HUM : "); OLED_PrintNum(hum); OLED_PrintStr(" %    ");
    OLED_SetCursor(4, 0); OLED_PrintStr("PWM : "); OLED_PrintNum(pwm); OLED_PrintStr(" %    ");
    OLED_SetCursor(5, 0); OLED_PrintStr("LEAK: "); OLED_PrintNum((int)leak); OLED_PrintStr("      ");
    OLED_SetCursor(7, 0); OLED_PrintStr(st); OLED_PrintStr("     ");
}

/* --- Custom Integer String Helpers & ESP8266 ThingSpeak Telemetry --- */
unsigned int IntToStr(int val, char *buf)
{
    char tmp[6];
    unsigned int i = 0, j = 0;
    if (val < 0) { buf[j++] = '-'; val = -val; }
    if (val == 0) { buf[j++] = '0'; buf[j] = 0; return j; }
    while (val > 0) { tmp[i++] = (char)((val % 10) + '0'); val /= 10; }
    while (i > 0) buf[j++] = tmp[--i];
    buf[j] = 0;
    return j;
}

unsigned int AppendStr(char *dest, unsigned int pos, const char *src)
{
    while (*src) dest[pos++] = *src++;
    dest[pos] = 0;
    return pos;
}

unsigned int AppendInt(char *dest, unsigned int pos, int val)
{
    char num[7];
    IntToStr(val, num);
    return AppendStr(dest, pos, num);
}

void ESP8266_Init(void)
{
    SendData("AT+RST"); SendData(CRLF); Delay_ms(2000);
    SendData("AT+CWMODE=1"); SendData(CRLF); Delay_ms(500);
    SendData("AT+CWJAP=\""); SendData(WIFI_SSID);
    SendData("\",\""); SendData(WIFI_PASS);
    SendData("\""); SendData(CRLF); Delay_ms(4000);
}

void ESP8266_SendThingSpeak(int tmp, int hum, unsigned int leak, int pwm)
{
    char req[110];
    unsigned int len = 0;

    len = AppendStr(req, len, "GET /update?api_key=");
    len = AppendStr(req, len, TS_API_KEY);
    len = AppendStr(req, len, "&field1="); len = AppendInt(req, len, tmp);
    len = AppendStr(req, len, "&field2="); len = AppendInt(req, len, hum);
    len = AppendStr(req, len, "&field3="); len = AppendInt(req, len, (int)leak);
    len = AppendStr(req, len, "&field4="); len = AppendInt(req, len, pwm);
    len = AppendStr(req, len, "\r\n");

    SendData("AT+CIPSTART=\"TCP\",\"184.106.153.149\",80");
    SendData(CRLF); Delay_ms(1000);

    SendData("AT+CIPSEND="); UART_OutUDec(len);
    SendData(CRLF); Delay_ms(500);

    SendData(req); Delay_ms(1000);
    SendData("AT+CIPCLOSE"); SendData(CRLF);
}