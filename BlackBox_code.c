/* PIC16F877A, HI-TECH PICC 9.83, 20 MHz. Set configuration in MPLAB.
   Educational Proteus demonstration. RTC must use 24-hour format. */
#define _XTAL_FREQ 20000000UL
#include <pic.h>
typedef unsigned char byte;
typedef unsigned int word;
#define SET_CLOCK 0
#define WAIT() __delay_us(6)
volatile byte accident;
byte speed[30],temp[30],flags[30],head,count;
byte clockbuf[7],stamp[7],info[2],bad,held,slot;
void interrupt irq(void){
    if(INTF){ INTE=0; INTF=0; accident=1; }
}
void arm(void){
    head=count=0;
    held=accident=0;
    INTF=0; INTE=1;
}
/* LCD: whole-port writes avoid PIC read-modify-write on PORTD. */
void nib(byte x){
    PORTD=x; __delay_us(2); PORTD=x|2; __delay_us(2); PORTD=x;
    __delay_us(55);
}
void lcd(byte x,byte rs){
    nib((x&240)|rs); nib((x<<4)|rs);
}
void clearScreen(void){lcd(1,0); __delay_ms(3);}
void initLCD(void){
    __delay_ms(20); nib(48); __delay_ms(5); nib(48); __delay_ms(1);
    nib(48); nib(32); lcd(40,0); lcd(12,0); lcd(6,0); clearScreen();
}
void row(byte n){
    lcd(n==0?0x80:n==1?0xc0:n==2?0x94:0xd4,0);
}
/* Common formatter. uart=0 selects LCD. */
byte uart;
void emit(byte c){
    if(uart){while(!TXIF){} TXREG=c;} else lcd(c,1);
}
void say(const char *p){while(*p)emit(*p++);}
void two(byte v){emit('0'+v/10);emit('0'+v%10);}
void three(byte v){emit('0'+v/100);two(v%100);}
void bcd(byte v){emit('0'+(v>>4));emit('0'+(v&15));}
void timeText(void){bcd(stamp[2]);emit(':');bcd(stamp[1]);emit(':');bcd(stamp[0]);}
/* Software I2C: output latch bits 3,4 always zero. Release via TRIS.
   RC0 drives the alarm. Never use bit writes on PORTC. */
void sclHigh(void){
    byte timeout=250;
    TRISC3=1;
    while(!RC3 && --timeout){}
    if(!RC3)bad=1;
    WAIT();
}
void startBus(void){
    TRISC4=1; WAIT(); sclHigh(); if(!RC4)bad=1;
    TRISC4=0; WAIT(); TRISC3=0; WAIT();
}
void stopBus(void){
    TRISC4=0; WAIT(); sclHigh(); TRISC4=1; WAIT();
}
void sendByte(byte v){
    byte i;
    for(i=8;i;i--){
        TRISC4=(v&128)?1:0; WAIT(); sclHigh(); TRISC3=0; WAIT(); v<<=1;
    }
    TRISC4=1; WAIT(); sclHigh(); if(RC4)bad=1; TRISC3=0; WAIT();
}
byte receive(byte last){
    byte i,v=0;
    TRISC4=1;
    for(i=8;i;i--){
        WAIT(); sclHigh(); v=(v<<1)|RC4; TRISC3=0; WAIT();
    }
    TRISC4=last; WAIT(); sclHigh(); TRISC3=0; WAIT(); TRISC4=1;
    return v;
}
void rtcRead(void){
    byte i;
    startBus();sendByte(0xd0);sendByte(0);startBus();sendByte(0xd1);
    for(i=0;i<7;i++)clockbuf[i]=receive(i==6);
    stopBus();
}
void setTime(void){
    startBus();sendByte(0xd0);sendByte(0);
    /* BCD seconds, minutes, hours, weekday, date, month, year */
    sendByte(0x00);sendByte(0x25);sendByte(0x14);sendByte(7);
    sendByte(0x26);sendByte(0x12);sendByte(0x26);stopBus();
}
/* Eight 128-byte slots. Header at 0..8, samples at 16..105.
   Each 3-byte sample is written separately, avoiding a page crossing
   by placing 16 samples on page one and 14 on page two. */
void addressEE(byte offset){
    startBus();sendByte(0xa0);sendByte(slot>>1);
    sendByte(((slot&1)<<7)|offset);
}
void readAt(byte offset){addressEE(offset);startBus();sendByte(0xa1);}
void finishWrite(void){stopBus();__delay_ms(12);}
void mark(byte v){addressEE(0);sendByte(v);finishWrite();}
byte marker(void){
    byte m;readAt(0);m=receive(1);stopBus();return m;
}
byte nextIndex(byte v){return v==29?0:v+1;}
byte oldest(void){return count==30?head:0;}
byte sampleByte(byte index,byte field){
    if(!field)return speed[index];
    if(field==1)return temp[index];
    return flags[index];
}
void saveEvent(void){
    byte i,j,k;
    for(slot=0;slot<8;slot++){
        if(marker()!=0xa5)break;
        if(bad)return;
    }
    if(slot==8 || bad)return;
    mark(0); if(marker()!=0 || bad){bad=1;return;}
    addressEE(1);sendByte(count);
    for(i=0;i<7;i++)sendByte(stamp[i]);
    finishWrite();
    k=oldest();
    for(i=0;i<count && !bad;i++){
        addressEE(16+3*i);
        for(j=0;j<3;j++)sendByte(sampleByte(k,j));
        finishWrite();k=nextIndex(k);
    }
    /* Verify before committing the valid marker. */
    readAt(1);if(receive(0)!=count)bad=1;
    for(i=0;i<7;i++)if(receive(i==6)!=stamp[i])bad=1;
    stopBus();k=oldest();
    if(count){
        readAt(16);
        for(i=0;i<count;i++){
            for(j=0;j<3;j++)
                if(receive(i+1==count && j==2)!=sampleByte(k,j))bad=1;
            k=nextIndex(k);
        }
        stopBus();
    }
    if(!bad){mark(0xa5);if(marker()!=0xa5)bad=1;}
}
void playback(void){
    byte i,n,f;
    if(marker()!=0xa5 || bad){say("Empty or unreadable\r\n");return;}
    readAt(1);n=receive(0);
    for(i=0;i<7;i++)stamp[i]=receive(i==6);
    stopBus();if(n>30 || bad){say("Invalid header\r\n");return;}
    say("Event ");emit('1'+slot);say(" 20");bcd(stamp[6]);emit('-');
    bcd(stamp[5]);emit('-');bcd(stamp[4]);emit(' ');timeText();
    say("\r\nNo,km/h,C,Fuel%,Brake\r\n");
    for(i=0;i<n && !bad && (held || !accident);i++){
        readAt(16+3*i);info[0]=receive(0);info[1]=receive(0);f=receive(1);stopBus();
        two(i+1);emit(',');three(info[0]);emit(',');three(info[1]);emit(',');
        three(f&127);emit(',');emit('0'+(f>>7));say("\r\n");
    }
}
void command(byte c){
    uart=1;bad=0;
    if(c=='H'||c=='h'){
        say("Saved slots: ");
        for(slot=0;slot<8;slot++)if(marker()==0xa5)emit('1'+slot);
        say("\r\n");
    }else if(c>='1'&&c<='8'){slot=c-'1';playback();}
    else if(c=='X' && RB1==0 && RB0){
        for(slot=0;slot<8;slot++){mark(0);if(marker()!=0)bad=1;}
        if(!bad)say("History cleared\r\n");
    }else if(c!='\r'&&c!='\n')say("H list | 1-8 play | R resume\r\n");
    if(bad)say("EEPROM error\r\n");
    uart=0;
}
byte analogValue(byte channel,byte limit){
    word raw;
    ADCON0=0x81|(channel<<3);__delay_us(30);
    ADCON0|=4;while(ADCON0&4){}
    raw=((word)ADRESH<<8)|ADRESL;
    return (raw*(unsigned long)limit+511UL)/1023UL;
}
void sample(void){
    byte a,b,f;
    a=analogValue(0,200);b=analogValue(1,150);f=analogValue(2,100);
    if(RB2)f|=128;
    if(accident)return;
    speed[head]=a;temp[head]=b;flags[head]=f;
    head=nextIndex(head);if(count<30)count++;
    row(0);say("SPEED : ");three(a);say(" km/h");
    row(1);say("TEMP  : ");three(b);say(" C");
    row(2);say("BRAKE:");if(f&128)say("ON ");else say("OFF");
    say(" FUEL:");three(f&127);emit('%');
    row(3);say("RECORDING  ");two(count);say("/30");
}
void capture(void){
    byte i;
    held=1;PORTC=1;bad=0;rtcRead();
    for(i=0;i<7;i++)stamp[i]=clockbuf[i];
    clearScreen();row(0);say("ACCIDENT DETECTED");
    row(1);say("SAVING...");
    if(!bad)saveEvent();
    for(i=0;i<20;i++)__delay_ms(10);PORTC=0;row(1);
    if(bad)say("I2C SAVE FAILED");
    else if(slot==8)say("FULL - NOT SAVED");
    else{say("DATA SAVED #");emit('1'+slot);}
    row(2);say("TIME : ");timeText();
    row(3);say("RECORDS : 00");two(count);
}
void main(void){
    byte previous=255,c;
    INTCON = 0;
    INTEDG = 0;  /* RB0 interrupt on falling edge */
    TRISA = 0xFF;
    TRISB = 0xFF;
    PORTC=0;TRISC=0xfe;PORTD=0;TRISD=0;ADCON1=0x82;
    SPBRG=129;TXSTA=0x24;RCSTA=0x90;
    initLCD();bad=0;rtcRead();
    if(!bad && (SET_CLOCK || (clockbuf[0]&128) || !clockbuf[4] || !clockbuf[5]))setTime();
    rtcRead();
    if(bad || (clockbuf[2]&64) || (clockbuf[0]&128)){
        say("CHECK RTC / I2C");while(1){}
    }
    arm();GIE=1;
    while(1){
        if(accident && !held)capture();
        c=0;
        if(OERR){CREN=0;CREN=1;}
        if(RCIF)c=RCREG;
        if(held){
            if((!RB1 || c=='R'||c=='r') && RB0){
                __delay_ms(25);
                if(RB0){clearScreen();previous=255;arm();}
            }else if(c)command(c);
        }else{
            if(c && !accident)command(c);
            bad=0;rtcRead();
            if(bad){row(3);say("RTC ERROR       ");previous=255;}
            else if(clockbuf[0]!=previous && !accident){
                previous=clockbuf[0];sample();
            }
        }
        __delay_ms(10);
    }
}
