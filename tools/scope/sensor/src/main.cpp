// ESP32-S3-DevKitC-1 N8, built-in USB Serial/JTAG. ADXL345, 4-wire SPI.
#include <Arduino.h>
#include <SPI.h>

namespace {
constexpr int cs=10;
constexpr uint8_t id=0x00, rate=0x2c, power=0x2d, interrupts=0x30,
                  format=0x31, xyz=0x32, fifo=0x38, count=0x39;
constexpr unsigned periodLimit=90000000, block=16, frameSize=31;
uint8_t tx[block*frameSize];
size_t used;
bool running;
uint32_t sequence,started,last;

void selectChip(uint8_t command) {
    SPI.beginTransaction(SPISettings(4000000,MSBFIRST,SPI_MODE3));
    digitalWrite(cs,LOW);
    SPI.transfer(command);
}
void deselect(){digitalWrite(cs,HIGH);SPI.endTransaction();}
uint8_t get(uint8_t reg){selectChip(0x80|reg);auto b=SPI.transfer(0);deselect();return b;}
void put(uint8_t reg,uint8_t value){selectChip(reg);SPI.transfer(value);deselect();}
bool sendBatch(){
    size_t len=used;
    used=0;
    return !len || Serial.write(tx,len)==len;
}
void stop(const char* msg){
    if(running){put(power,0);put(fifo,0);}
    running=false;
    Serial.println(sendBatch()?msg:"ERR USB");
}
void start(){
    if(running){stop("ERR busy");return;}
    if(get(id)!=0xe5){stop("ERR ADXL345 ID");return;}
    put(power,0);put(fifo,0);
    put(format,0x0b); // right justified, FULL_RES, +/-16 g
    put(rate,0x0f);   // normal power, 3200 samples/s
    put(fifo,0x80);   // stream
    if(get(format)!=0x0b || get(rate)!=0x0f || get(fifo)!=0x80){
        stop("ERR config");return;
    }
    // Clear old data-related interrupt flags before starting a new capture.
    selectChip(0xc0|xyz);
    for(int i=0;i<6;i++)SPI.transfer(0);
    deselect();delayMicroseconds(6);
    sequence=0;
    running=true;put(power,8);
    if(get(power)!=8){stop("ERR measure");return;}
    started=last=micros();
    Serial.println("READY ADXL345 3200");
}
uint16_t crc(const uint8_t* p){
    uint16_t c=0xffff;
    for(int i=0;i<26;i++){
        c^=uint16_t(p[i])<<8;
        for(int k=0;k<8;k++) c=c&0x8000?(c<<1)^0x1021:c<<1;
    }
    return c;
}
void hexField(uint8_t* p,uint32_t value,unsigned n){
    while(n){p[--n]="0123456789ABCDEF"[value&15];value>>=4;}
}
} // namespace

void setup(){
    pinMode(cs,OUTPUT);digitalWrite(cs,HIGH);
    SPI.begin(12,13,11,cs);
    Serial.setTxBufferSize(4096);
    Serial.begin(921600);
}
void loop(){
    if(Serial.available()){
        int cmd=Serial.read();
        if(cmd=='?'&&!running)Serial.println("SCOPE345 V1");
        if(cmd=='B')start();
        if(cmd=='E')stop("END");
    }
    if(!running){delay(1);return;}
    if(!Serial || micros()-last>100000 || micros()-started>periodLimit){stop("ERR timeout");return;}
    unsigned depth=get(count)&63;
    if(depth>=32 || (get(interrupts)&1)){stop("ERR overrun");return;}
    if(!depth){delayMicroseconds(40);return;}
    last=micros();
    uint8_t* p=tx+used;
    hexField(p,sequence++,6);hexField(p+6,last-started,8);
    // Each CS cycle pops exactly one XYZ vector, low byte first.
    selectChip(0xc0|xyz);
    bool clipped=false;
    for(int i=0;i<3;i++){
        uint16_t raw=SPI.transfer(0);
        raw|=uint16_t(SPI.transfer(0))<<8;
        const int16_t value=int16_t(raw);
        // At 3200 Hz the least significant bit is always zero.
        if(value<=-4094 || value>=4094)clipped=true;
        hexField(p+14+4*i,raw,4);
    }
    deselect();delayMicroseconds(6); // ADXL345 FIFO pop needs at least 5 us
    if(clipped){stop("ERR clipping");return;}
    hexField(p+26,crc(p),4);p[30]='\n';
    used+=frameSize;
    if(used==sizeof(tx) && !sendBatch())stop("ERR USB");
}
