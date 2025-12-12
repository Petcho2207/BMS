#include <Arduino.h>
#include <SPI.h>
#include <mcp2515.h>
#include <cstring>   // สำหรับ memcpy

// ---------------------------
// STRUCT & BUFFER
// ---------------------------
struct CanMessage {
    uint32_t id;
    uint8_t dlc;
    uint8_t data[8];
};

#define RING_SIZE 64
CanMessage ringBuf[RING_SIZE];
volatile uint8_t rb_head = 0;
volatile uint8_t rb_tail = 0;

// ---------------------------
// MCP2515
// ---------------------------
MCP2515 mcp2515(5); // CS=5 (แก้ตามบอร์ดของคุณ)

// ---------------------------
// RING BUFFER FUNCTIONS
// ---------------------------
bool ringIsFull() {
    return (uint8_t)(rb_head + 1) % RING_SIZE == rb_tail;
}

bool ringIsEmpty() {
    return rb_head == rb_tail;
}

void ringPush(const CanMessage &msg) {
    if (!ringIsFull()) {
        ringBuf[rb_head] = msg;
        rb_head = (rb_head + 1) % RING_SIZE;
    }
}

bool ringPop(CanMessage &out) {
    if (!ringIsEmpty()) {
        out = ringBuf[rb_tail];
        rb_tail = (rb_tail + 1) % RING_SIZE;
        return true;
    }
    return false;
}

// ---------------------------
// DECODERS (เหมือนเดิม)
// ---------------------------
void decodeStackResponse(const CanMessage &m) {
    uint8_t stack = m.data[0];
    uint16_t volt = (m.data[1] << 8) | m.data[2];
    int16_t curr = (int16_t)((m.data[3] << 8) | m.data[4]);
    uint8_t soc = m.data[5];

    Serial.printf("[STACK %d] V=%.2f  A=%.1f  SOC=%d%%\n",
                  stack,
                  volt / 100.0,
                  curr / 10.0,
                  soc);
}

void decodeFault(const CanMessage &m) {
    if (m.id != 0x700) {
        Serial.println("[FAULT] Warning: Received non-0x700 message in decodeFault()");
        return;
    }

    if (m.dlc < 7) {
        Serial.println("[FAULT] Error: Fault message length invalid!");
        return;
    }

    Serial.println("========== SUMMARY FAULT ==========");

    for (int i = 0; i < 6; i++) {
        uint8_t bitmap = m.data[i];

        Serial.printf("Stack %d Fault Bitmap (0x%02X):\n", i + 1, bitmap);

        if (bitmap == 0x00) {
            Serial.println("   ✓ No Faults");
            continue;
        }

        Serial.println("   ⚠ Fault Detected:");
        if (bitmap & 0x01) Serial.println("      - Over current fault");
        if (bitmap & 0x02) Serial.println("      - Under temp fault");
        if (bitmap & 0x04) Serial.println("      - Over temp fault");
        if (bitmap & 0x08) Serial.println("      - Under volt stack fault");
        if (bitmap & 0x10) Serial.println("      - Over volt stack fault");
        if (bitmap & 0x20) Serial.println("      - Under volt cell fault");
        if (bitmap & 0x40) Serial.println("      - Over volt cell fault");
        if (bitmap & 0x80) Serial.println("      - Reserved bit set");
    }

    uint8_t sysFault = m.data[6];
    Serial.printf("System Fault: 0x%02X\n", sysFault);

    if (sysFault == 0x00) {
        Serial.println("   ✓ No System Faults");
    } else {
        Serial.println("   ⚠ System Fault Detected:");
        if (sysFault & 0x01) Serial.println("      - Contactor fault");
        if (sysFault & 0x02) Serial.println("      - Precharge fault");
        if (sysFault & 0x04) Serial.println("      - CAN communication fault");
        if (sysFault & 0x08) Serial.println("      - Pack overcurrent");
        if (sysFault & 0x10) Serial.println("      - Hardware safety error");
        if (sysFault & 0x20) Serial.println("      - Isolation fault");
        if (sysFault & 0x40) Serial.println("      - Measurement error");
        if (sysFault & 0x80) Serial.println("      - Internal system fault");
    }

    Serial.println("==================================");
}

void decodeTemperature(const CanMessage &m) {
    uint8_t st = m.data[0];
    float ic = m.data[1];
    float t1 = m.data[2];
    float t2 = m.data[3];

    Serial.printf("[TEMP stack=%d] IC=%.1f  T1=%.1f  T2=%.1f\n",
                  st, ic, t1, t2);
}

void decodeNormalData(const CanMessage &m) {
    uint8_t stack = m.id - 0x200;   // 0..5

    uint16_t pack_raw = (m.data[0] << 8) | m.data[1];
    int16_t  curr_raw = (int16_t)((m.data[2] << 8) | m.data[3]);
    uint16_t vmin_raw = (m.data[4] << 8) | m.data[5];
    uint16_t vmax_raw = (m.data[6] << 8) | m.data[7];

    float pack_voltage = pack_raw * 0.01f;
    float current      = curr_raw * 0.1f;
    float vmin         = vmin_raw * 0.001f;
    float vmax         = vmax_raw * 0.001f;

    Serial.printf("[STACK %d] Vpack=%.2fV  I=%.1fA  Vmin=%.3fV  Vmax=%.3fV\n",
                  stack + 1, pack_voltage, current, vmin, vmax);
}

void decodeTemperatureData(const CanMessage &m) {
    uint8_t stack = m.id - 0x400;   // 0..5

    uint16_t tIC_raw = (m.data[0] << 8) | m.data[1];
    uint16_t t1_raw  = (m.data[2] << 8) | m.data[3];
    uint16_t t2_raw  = (m.data[4] << 8) | m.data[5];

    float tIC = tIC_raw * 0.1f;
    float t1  = t1_raw  * 0.1f;
    float t2  = t2_raw  * 0.1f;

    Serial.printf("[TEMP STACK %d] IC=%.1f°C  T1=%.1f°C  T2=%.1f°C\n",
                  stack + 1, tIC, t1, t2);
}

void decodeVoltageData(const CanMessage &m) {
    uint16_t stack = 0;
    uint16_t block = 0;

    if (m.id >= 0x600 && m.id <= 0x602) { stack = 1; block = m.id - 0x600; }
    else if (m.id >= 0x604 && m.id <= 0x606) { stack = 2; block = m.id - 0x604; }
    else if (m.id >= 0x608 && m.id <= 0x60A) { stack = 3; block = m.id - 0x608; }
    else if (m.id >= 0x60C && m.id <= 0x60F) { stack = 4; block = m.id - 0x60C; }
    else if (m.id >= 0x610 && m.id <= 0x613) { stack = 5; block = m.id - 0x610; }
    else if (m.id >= 0x614 && m.id <= 0x617) { stack = 6; block = m.id - 0x614; }
    else return;

    float c1 = (m.data[0] << 8) | m.data[1]; c1 /= 1000.0f;
    float c2 = (m.data[2] << 8) | m.data[3]; c2 /= 1000.0f;
    float c3 = (m.data[4] << 8) | m.data[5]; c3 /= 1000.0f;
    float c4 = (m.data[6] << 8) | m.data[7]; c4 /= 1000.0f;

    Serial.printf("[Stack %d] Block %d: %.3fV %.3fV %.3fV %.3fV\n",
                  stack, block, c1, c2, c3, c4);
}

// ---------------------------
// PROCESS FUNCTION
// ---------------------------
void processCan(const CanMessage &m) {
    if (m.id >= 0x200 && m.id <= 0x205) {
        decodeNormalData(m);
        return;
    }

    if (m.id >= 0x400 && m.id <= 0x405) {
        decodeTemperatureData(m);
        return;
    }

    if (m.id >= 0x600 && m.id <= 0x617) {
        decodeVoltageData(m);
        return;
    }

    if (m.id == 0x700) {
        decodeFault(m);
        return;
    }

    /* switch (m.id) {
        case 0x180: decodeStackResponse(m); break;
        case 0x181: decodeTemperature(m);   break;
        case 0x182: decodeFault(m);         break;
        default:
            Serial.printf("[OTHER ID:0x%X] DLC=%d\n", m.id, m.dlc);
            break;
    } */
}

// ======================================================
// ส่วนเพิ่ม: ฟังก์ชันส่ง CAN สำหรับ config parameter
// ======================================================

// ตัวอย่าง: ใช้ CAN ID 0x7E0 เป็น "Config Command"
// NOTE: ฝั่ง ECU หลักต้องเขียน processCANCommand ให้รับรูปแบบนี้เอง
const uint32_t CONFIG_CMD_ID = 0x7E0;

// แพ็กค่าป้องกันเข้าเป็น frame เดียวแบบง่ายๆ (fixed set ตามที่ถาม)
void sendDefaultProtectionConfig() {
    // ค่าที่ต้องการตั้ง
    float temp_max          = 35.0f;
    float temp_min          = 23.0f;
    float cell_v_max        = 4.3f;
    float cell_v_min        = 3.1f;
    float pack_v_max        = 43.0f;
    float pack_v_min        = 32.0f;
    float current_max       = 50.0f;
    float volt_diff_balance = 0.05f;

    // ตัวอย่างการส่งแบบ "หลายเฟรม" ง่ายๆ: แยกกลุ่มละ 2 ค่า
    // Frame 1: temp_max, temp_min
    {
        struct can_frame frame;
        frame.can_id  = CONFIG_CMD_ID;
        frame.can_dlc = 8;

        // ใส่ "รหัสคำสั่ง" ที่ byte0 ให้ ECU รู้ว่า frame นี้คืออะไร
        frame.data[0] = 0x01; // cmd = 1: temp limits
        // pack เป็น int16 องศาเซลเซียส * 10
        int16_t tmax_i = (int16_t)(temp_max * 10.0f);
        int16_t tmin_i = (int16_t)(temp_min * 10.0f);

        frame.data[1] = (uint8_t)((tmax_i >> 8) & 0xFF);
        frame.data[2] = (uint8_t)( tmax_i       & 0xFF);
        frame.data[3] = (uint8_t)((tmin_i >> 8) & 0xFF);
        frame.data[4] = (uint8_t)( tmin_i       & 0xFF);
        frame.data[5] = 0;
        frame.data[6] = 0;
        frame.data[7] = 0;

        mcp2515.sendMessage(&frame);
    }

    // Frame 2: cell_v_max, cell_v_min
    {
        struct can_frame frame;
        frame.can_id  = CONFIG_CMD_ID;
        frame.can_dlc = 8;
        frame.data[0] = 0x02; // cmd = 2: cell voltage limits

        // หน่วยเป็น mV
        uint16_t cmax_i = (uint16_t)(cell_v_max * 1000.0f);
        uint16_t cmin_i = (uint16_t)(cell_v_min * 1000.0f);

        frame.data[1] = (uint8_t)((cmax_i >> 8) & 0xFF);
        frame.data[2] = (uint8_t)( cmax_i       & 0xFF);
        frame.data[3] = (uint8_t)((cmin_i >> 8) & 0xFF);
        frame.data[4] = (uint8_t)( cmin_i       & 0xFF);
        frame.data[5] = 0;
        frame.data[6] = 0;
        frame.data[7] = 0;

        mcp2515.sendMessage(&frame);
    }

    // Frame 3: pack_v_max, pack_v_min
    {
        struct can_frame frame;
        frame.can_id  = CONFIG_CMD_ID;
        frame.can_dlc = 8;
        frame.data[0] = 0x03; // cmd = 3: pack voltage limits

        uint16_t pmax_i = (uint16_t)(pack_v_max * 10.0f); // เช่น หน่วย 0.1V
        uint16_t pmin_i = (uint16_t)(pack_v_min * 10.0f);

        frame.data[1] = (uint8_t)((pmax_i >> 8) & 0xFF);
        frame.data[2] = (uint8_t)( pmax_i       & 0xFF);
        frame.data[3] = (uint8_t)((pmin_i >> 8) & 0xFF);
        frame.data[4] = (uint8_t)( pmin_i       & 0xFF);
        frame.data[5] = 0;
        frame.data[6] = 0;
        frame.data[7] = 0;

        mcp2515.sendMessage(&frame);
    }

    // Frame 4: current_max, volt_diff_balance
    {
        struct can_frame frame;
        frame.can_id  = CONFIG_CMD_ID;
        frame.can_dlc = 8;
        frame.data[0] = 0x04; // cmd = 4: current + balance diff

        // ตัวอย่าง: current_max หน่วย 0.1A, volt_diff_balance หน่วย mV
        uint16_t imax_i   = (uint16_t)(current_max * 10.0f);
        uint16_t vdiff_i  = (uint16_t)(volt_diff_balance * 1000.0f);

        frame.data[1] = (uint8_t)((imax_i >> 8) & 0xFF);
        frame.data[2] = (uint8_t)( imax_i       & 0xFF);
        frame.data[3] = (uint8_t)((vdiff_i >> 8) & 0xFF);
        frame.data[4] = (uint8_t)( vdiff_i       & 0xFF);
        frame.data[5] = 0;
        frame.data[6] = 0;
        frame.data[7] = 0;

        mcp2515.sendMessage(&frame);
    }

    Serial.println("[CONFIG] Sent default protection config via CAN.");
}

// ส่งคำสั่งตั้งค่า param เดียว
void sendSingleParam(const String &name, float value) {
    struct can_frame frame;
    frame.can_id  = CONFIG_CMD_ID;
    frame.can_dlc = 8;
    memset(frame.data, 0, sizeof(frame.data));

    uint8_t cmd = 0xFF;
    int16_t s16 = 0;
    uint16_t u16 = 0;

    if (name.equalsIgnoreCase("temp_max")) {
        cmd = 0x10;
        s16 = (int16_t)(value * 10.0f);        // 0.1°C
        frame.data[1] = (s16 >> 8) & 0xFF;
        frame.data[2] =  s16       & 0xFF;
    } else if (name.equalsIgnoreCase("temp_min")) {
        cmd = 0x11;
        s16 = (int16_t)(value * 10.0f);
        frame.data[1] = (s16 >> 8) & 0xFF;
        frame.data[2] =  s16       & 0xFF;
    } else if (name.equalsIgnoreCase("cell_max")) {
        cmd = 0x12;
        u16 = (uint16_t)(value * 1000.0f);     // mV
        frame.data[1] = (u16 >> 8) & 0xFF;
        frame.data[2] =  u16       & 0xFF;
    } else if (name.equalsIgnoreCase("cell_min")) {
        cmd = 0x13;
        u16 = (uint16_t)(value * 1000.0f);
        frame.data[1] = (u16 >> 8) & 0xFF;
        frame.data[2] =  u16       & 0xFF;
    } else if (name.equalsIgnoreCase("pack_max")) {
        cmd = 0x14;
        u16 = (uint16_t)(value * 10.0f);       // 0.1V
        frame.data[1] = (u16 >> 8) & 0xFF;
        frame.data[2] =  u16       & 0xFF;
    } else if (name.equalsIgnoreCase("pack_min")) {
        cmd = 0x15;
        u16 = (uint16_t)(value * 10.0f);
        frame.data[1] = (u16 >> 8) & 0xFF;
        frame.data[2] =  u16       & 0xFF;
    } else if (name.equalsIgnoreCase("current_max")) {
        cmd = 0x16;
        u16 = (uint16_t)(value * 10.0f);       // 0.1A
        frame.data[1] = (u16 >> 8) & 0xFF;
        frame.data[2] =  u16       & 0xFF;
    } else if (name.equalsIgnoreCase("volt_diff")) {
        cmd = 0x17;
        u16 = (uint16_t)(value * 1000.0f);     // mV
        frame.data[1] = (u16 >> 8) & 0xFF;
        frame.data[2] =  u16       & 0xFF;
    } else {
        Serial.println("[CMD] Unknown parameter");
        return;
    }

    frame.data[0] = cmd;
    mcp2515.sendMessage(&frame);

    Serial.print("[CONFIG] Sent ");
    Serial.print(name);
    Serial.print(" = ");
    Serial.println(value);
}

// ส่งคำสั่ง save
void sendOkCommand() {
    struct can_frame frame;
    frame.can_id  = CONFIG_CMD_ID;
    frame.can_dlc = 1;
    memset(frame.data, 0, sizeof(frame.data));
    frame.data[0] = 0x21;   // cmd save

    mcp2515.sendMessage(&frame);
    Serial.println("[CONFIG] Sent OK command");
}
void sendSaveCommand() {
    struct can_frame frame;
    frame.can_id  = CONFIG_CMD_ID;
    frame.can_dlc = 1;
    memset(frame.data, 0, sizeof(frame.data));
    frame.data[0] = 0x22;   // cmd SAVE (write to flash)

    mcp2515.sendMessage(&frame);
    Serial.println("[CONFIG] Sent SAVE command (to flash)");
}

// ฟังก์ชันอ่านคำสั่งจาก Serial Monitor
void handleSerialCommand() {
    static String line;

    while (Serial.available()) {
        char c = Serial.read();
        if (c == '\r') continue;

        if (c == '\n') {
            line.trim();
            if (line.length() == 0) {
                line = "";
                return;
            }

            Serial.print("[CMD] ");
            Serial.println(line);

            // รูปแบบที่รองรับ:
            //   set temp_max 40.5
            //   ok
            if (line.equalsIgnoreCase("ok")) {
                sendOkCommand();
            } else if (line.equalsIgnoreCase("save")) {
                sendSaveCommand();
            } else if (line.startsWith("set ")) {
                int firstSpace  = line.indexOf(' ');
                int secondSpace = line.indexOf(' ', firstSpace + 1);
                if (secondSpace < 0) {
                    Serial.println("[CMD] Usage: set <name> <value>");
                } else {
                    String name     = line.substring(firstSpace + 1, secondSpace);
                    String valueStr = line.substring(secondSpace + 1);
                    float value     = valueStr.toFloat();
                    sendSingleParam(name, value);
                }
            } else {
                Serial.println("[CMD] Unknown command. Use: set / save");
            }

            line = "";
        } else {
            line += c;
        }
    }
}

// ---------------------------
// SETUP
// ---------------------------
void setup() {
    Serial.begin(115200);
    delay(300);

    Serial.println("Init MCP2515...");

    SPI.begin();
    mcp2515.reset();
    mcp2515.setBitrate(CAN_250KBPS, MCP_8MHZ);
    mcp2515.setNormalMode();

    Serial.println("MCP2515 OK.");
    Serial.println("Type 'conf' + ENTER in Serial Monitor to send default protection config via CAN.");
}

// ---------------------------
// MAIN LOOP
// ---------------------------
void loop() {
    struct can_frame frame;

    // READ CAN FAST → PUSH TO RING BUFFER
    if (mcp2515.readMessage(&frame) == MCP2515::ERROR_OK) {
        CanMessage msg;
        msg.id  = frame.can_id;
        msg.dlc = frame.can_dlc;
        memcpy(msg.data, frame.data, frame.can_dlc);

        ringPush(msg);
    }

    // SLOW PROCESSING (decode receive)
    CanMessage out;
    while (ringPop(out)) {
        processCan(out);
    }
    handleSerialCommand();
    
}