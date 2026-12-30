/**
 * ESP32 童车控制固件 v4
 * ==================== 稳定版 stable-1（2026-12-30 暂定） ====================
 * 转向参数：kp=1.6, kd=0.03, deadband=1.0%, smin=32%, smax=100%, smin*tanh(err/3)
 * 驱动参数：dmax=100%, drvDir=-1；参数版本 pv=4（Flash 自动重置为以上默认）
 * 手柄：Xbox BLE，RT/LT 油门，左摇杆横向转向（死区 4% 线性），A 急停，Start 切模式
 * 页面：仅「方向标定 + 手柄状态」两页（约 4KB），中位微调 ±0.5/±0.1
 * =====================================================================
 * - WiFi AP: CarBridge / 12345678
 * - HTTP:80   手机精简页面（方向标定 / 手柄状态）
 * - WS:81    WebSocket 实时状态 + 指令
 * - TCP:23   旧上位机兼容（PING/STOP/MODE/SET_TGT/SET_DRV/POT_x）
 * - Xbox Series 手柄 BLE 直连（RT/LT 油门，左摇杆横向转向，A 急停，Start 切模式）
 * - 串口 UART0（USB/CH340，115200 8N1）给车上 Ubuntu ROS：C/MODE/STOP/PING
 * - 控制权：急停 > 手动（手机/TCP/手柄）> ROS，超时 400ms 归零
 * - 转向归一化（-100..100）PD 闭环、死区 1.0%、smin*tanh 静摩擦补偿
 * - 仪表屏 UART2（GPIO16/17，115200）：VP 0x1000~0x1004
 * - 失联看门狗（手机锁屏/断网自动停车）
 * - 标定值与参数存 Flash（Preferences 命名空间 "car"）
 */
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <Preferences.h>
#include <esp_adc_cal.h>
#include <esp_task_wdt.h>
#include <XboxSeriesXControllerESP32_asukiaaa.hpp>

/* ========== 引脚（任务书锁定，勿改） ========== */
#define PIN_POT     34
#define PIN_DRV_P1  25
#define PIN_DRV_P2  26
#define PIN_STR_P1  27
#define PIN_STR_P2  14
#define PIN_DRV_EN  12
#define PIN_STR_EN  13

/* ========== 仪表屏（迪文 T5L 串口版 OS，UART2 115200 8N1） ========== */
#define DASH_RX     16      /* ESP32 RX2 <- 屏 TXD */
#define DASH_TX     17      /* ESP32 TX2 -> 屏 RXD */
#define VP_MODE     0x1000  /* 0待机 1手动 2自动 3调试 4标定 5急停 */
#define VP_THROTTLE 0x1001  /* 0..100 */
#define VP_STEER    0x1002  /* -24..24，0 居中 */
#define VP_SPEED    0x1003  /* 0..25 km/h */
#define VP_BUS      0x1004  /* 1 = 收帧中 */

/* ========== Xbox Series 手柄 BLE 直连 ========== */
#define XBOX_CONTROLLER_MAC "C0:D6:D5:ED:29:6E"   /* 用户手柄蓝牙地址 */
static const int XBOX_TRIGGER_DEADZONE_PCT = 3;   /* 扳机死区 %（RT/LT） */
static const int XBOX_STEER_DEADZONE_PCT   = 4;   /* 左摇杆横向死区 %（中位抖动约±2%） */
static const int XBOX_STEER_DIR            = 1;   /* 转向方向：+1 正相，-1 反相 */
static XboxSeriesXControllerESP32_asukiaaa::Core xboxController(XBOX_CONTROLLER_MAC);

/* 手柄任务共享状态（xboxTask 写，loop 读） */
static volatile bool     gpConnected     = false;  /* 已连接且在收通知 */
static volatile int      gpThr           = 0;      /* -100..100 油门（扳机合成） */
static volatile int      gpSteer         = 0;      /* -100..100 转向（右摇杆横向） */
static volatile int      gpRawRT         = 0;      /* 手柄 RT 原始值（状态显示） */
static volatile int      gpRawLT         = 0;      /* 手柄 LT 原始值 */
static volatile int      gpRawLHori      = 32767;  /* 手柄左摇杆横向原始值 */
static volatile bool     gpReqEstop      = false;  /* A 键急停（边沿请求） */
static volatile bool     gpReqModeToggle = false;  /* Start 键切 NORMAL/CALIB（边沿请求） */

/* ========== 默认参数（Flash 无数据时使用） ========== */
#define DEF_POT_L   2613
#define DEF_POT_C   3521
#define DEF_POT_R   4095

/* ========== 运行时状态 ========== */
static int32_t potL = DEF_POT_L, potC = DEF_POT_C, potR = DEF_POT_R;
static float   kp         = 1.6f;      /* P 增益 */
static float   kd         = 0.03f;     /* D 增益（输出% / (位置%/秒)） */
static float   deadband   = 1.0f;      /* 死区 % */
static float   smax       = 100.0f;    /* 转向最大输出 % */
static float   dmax       = 100.0f;    /* 驱动最大输出 % */
static float   smin       = 32.0f;     /* 转向最小有效输出 %（克服静摩擦） */
static int32_t targetLimit = 100;      /* 目标归一化限幅（允许打到标定满行程） */
static int8_t   steerDir = -1;         /* 转向输出方向：+1 正相，-1 反相（电机接线方向） */
static int8_t   drvDir   = -1;         /* 驱动输出方向：+1 正相，-1 反相（油门反了，接线固定用软件翻） */
static float    centerTrim = 0.0f;     /* 中位微调 %：正值把中位零点往右移（回中偏左就加大） */
static float    errI       = 0.0f;     /* 小误差积分输出 %（消除回中稳态偏置） */
static uint32_t watchdogMs = 400;

static uint8_t  mode     = 0;          /* 0=CALIB, 1=NORMAL */
static int32_t  normTgt  = 0;          /* -90..90 */
static float    thrCmd   = 0;          /* -100..100 (web) 或 -dmax..dmax (TCP SET_DRV 后) */
static float    drvDuty  = 0;          /* 实际输出 % */
static float    steerOut = 0;          /* 实际输出 % */
static int32_t  potRaw   = 0;
static int32_t  pot      = 0;          /* 滤波后 */
static float    norm      = 0;         /* -100..100 */
static uint8_t  fault     = 0;

/* PD 与堵转保护状态 */
static float    normVelFilt = 0;       /* D 项速度低通滤波值 */
static float    prevNorm = 0;          /* 上一周期实际位置，算 D 项用 */
static uint32_t prevCtrlMs = 0;        /* 上一周期时刻 */
static uint32_t stallSinceMs = 0;      /* 堵转计时起点，0=未在堵转 */
static float    stallNormRef = 0;      /* 堵转判定参考位置 */
static uint32_t stallCutUntil = 0;     /* 堵转断输出截止时刻（到时自动重试，不永久锁死） */


/* 看门狗与控制源 */
static uint32_t lastCmdMs    = 0;      /* 任意控制源最近有效指令时刻（状态显示用） */
static uint32_t lastManualMs = 0;      /* 手动源（手机/TCP/手柄）最近有效动作时刻 */
static uint32_t lastRosMs    = 0;      /* 串口 ROS 最近有效指令时刻 */
static float    rosThr       = 0;      /* ROS 油门目标 %（-dmax..dmax） */
static int32_t  rosSteer     = 0;      /* ROS 转向目标 -100..100 */
static uint8_t  ctrlSrc      = 0;      /* 0=none 1=web 2=tcp 3=gamepad 4=ros */

/* 标定进行中（未保存） */
static int32_t  calC = -1, calL = -1, calR = -1;
static String   calMsg = "";

/* 循环频率 */
static uint32_t loopCount = 0;
static uint32_t loopHz     = 0;
static uint32_t hzWindowStart = 0;

/* ========== TCP 旧上位机 ========== */
static WiFiServer server(23);
static WiFiClient client;
static char rx_line[80];
static uint8_t rx_idx = 0;

/* ========== HTTP / WebSocket ========== */
static WebServer      web(80);
static WebSocketsServer wsServer(81);
static Preferences    prefs;

/* ========== 串口 ROS（UART0 / CH340，115200 8N1） ========== */
static char srx_line[80];
static uint8_t srx_idx = 0;

/* ========== 工具函数 ========== */
static float clampf(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

/* 电位器读数 -> 归一化 -100..100（三点分段，兼容两种接线方向；叠加中位微调） */
static float potToNorm(int32_t p) {
    float mid = (float)potC;
    float leftExt = (float)potL;   // 映射到 -100 的位置
    float rightExt = (float)potR;  // 映射到 +100 的位置
    float f = (float)p;
    float v;
    if (f <= mid) {
        if (leftExt <= mid) v = (f - mid) / (mid - leftExt) * 100.0f;
        else                v = (f - mid) / (mid - rightExt) * 100.0f;
    } else {
        if (rightExt >= mid) v = (f - mid) / (rightExt - mid) * 100.0f;
        else                 v = (f - mid) / (leftExt - mid) * 100.0f;
    }
    return clampf(clampf(v, -100.0f, 100.0f) - centerTrim, -100.0f, 100.0f);
}

/* ========== PWM 输出 ========== */
static void drive_pwm(float duty) {
    if (duty >  dmax) duty =  dmax;
    if (duty < -dmax) duty = -dmax;
    uint32_t cmp = (uint32_t)(fabsf(duty) / 100.0f * 1023.0f);
    if (duty >= 0) { ledcWrite(PIN_DRV_P1, cmp); ledcWrite(PIN_DRV_P2, 0); }
    else           { ledcWrite(PIN_DRV_P1, 0);    ledcWrite(PIN_DRV_P2, cmp); }
}

static void steer_pwm(float duty) {
    if (duty >  smax) duty =  smax;
    if (duty < -smax) duty = -smax;
    uint32_t cmp = (uint32_t)(fabsf(duty) / 100.0f * 1023.0f);
    if (duty >= 0) { ledcWrite(PIN_STR_P1, cmp); ledcWrite(PIN_STR_P2, 0); }
    else           { ledcWrite(PIN_STR_P1, 0);   ledcWrite(PIN_STR_P2, cmp); }
}



/* ========== 仪表屏驱动 ========== */
/* 屏固件只开放 VP 0x1000..0x1005。写帧：5A A5 LEN 82 VPH VPL <数据高字节在前>
   LEN = 3 + 2n，n 为字数（<=6 且为偶数）。屏固件是阻塞式收发，
   故把 5 个字合成一帧、间隔 50ms 发一次，避免其串口溢出丢帧。 */
static void dashWrite(uint16_t vp, const int16_t *v, uint8_t n) {
    if (n == 0 || n > 6) return;
    uint8_t f[6 + 12];
    f[0] = 0x5A;
    f[1] = 0xA5;
    f[2] = (uint8_t)(3 + 2 * n);
    f[3] = 0x82;
    f[4] = (uint8_t)(vp >> 8);
    f[5] = (uint8_t)(vp & 0xFF);
    for (uint8_t i = 0; i < n; i++) {
        f[6 + 2 * i] = (uint8_t)((uint16_t)v[i] >> 8);
        f[7 + 2 * i] = (uint8_t)((uint16_t)v[i] & 0xFF);
    }
    Serial2.write(f, (size_t)(6 + 2 * n));
}

static void dashUpdate() {
    static uint32_t lastDash = 0;
    uint32_t now = millis();
    if (now - lastDash < 50) return;
    lastDash = now;
    if (!Serial2.availableForWrite()) return;

    /* 模式：故障优先显示急停；CALIB 显示标定；NORMAL 显示手动 */
    int16_t m;
    if (fault)          m = 5;
    else if (mode == 0) m = 4;
    else                m = 1;

    /* 油门：油门杆位置百分比 0..100（倒车取绝对值，屏为单向表） */
    float thrPct = (dmax > 0.0f) ? fabsf(thrCmd) / dmax * 100.0f : 0.0f;
    if (thrPct > 100.0f) thrPct = 100.0f;

    /* 转向：电位器实际位置归一化 -100..100 映射到屏的 -24..24 */
    int16_t st = (int16_t)lroundf(norm * 24.0f / 100.0f);

    /* 速度：车无车速传感器，暂按油门比例估算（25 为满量程） */
    int16_t spd = (int16_t)lroundf(thrPct * 25.0f / 100.0f);

    /* 一帧写 VP1000..VP1004，VP1004 恒 1 表示主机在发帧 */
    int16_t v[5] = { m, (int16_t)lroundf(thrPct), st, spd, 1 };
    dashWrite(VP_MODE, v, 5);
}

/* ========== Xbox 手柄 BLE 任务（独立任务：扫描/连接阻塞不影响主循环与看门狗） ========== */
static void xboxTask(void *pv) {
    (void)pv;
    xboxController.begin();
    bool prevA = false, prevStart = false;
    for (;;) {
        xboxController.onLoop();
        bool conn = xboxController.isConnected() &&
                    !xboxController.isWaitingForFirstNotification();
        /* 连接但超过 1s 没收到通知（手柄关机/出范围）：视为无效，立即停 */
        uint32_t lastN = xboxController.getReceiveNotificationAt();
        if (conn && (lastN == 0 || (millis() - lastN) > 1000)) conn = false;
        gpConnected = conn;

        if (conn) {
            const XboxControllerNotificationParser &n = xboxController.xboxNotif;

            /* 油门：RT=前进，LT=倒车，同时按互相抵消 */
            const int32_t maxTrig = (int32_t)XboxControllerNotificationParser::maxTrig;
            int32_t tDead = maxTrig * XBOX_TRIGGER_DEADZONE_PCT / 100;
            int fwd = 0, rev = 0;
            if ((int32_t)n.trigRT > tDead)
                fwd = (int)(((int32_t)n.trigRT - tDead) * 100 / (maxTrig - tDead));
            if ((int32_t)n.trigLT > tDead)
                rev = (int)(((int32_t)n.trigLT - tDead) * 100 / (maxTrig - tDead));
            int thr = fwd - rev;
            if (thr > 100) thr = 100;
            if (thr < -100) thr = -100;

            /* 转向：左摇杆横轴，中位 + 死区，松杆回中 */
            const int32_t maxJoy = (int32_t)XboxControllerNotificationParser::maxJoy;
            int32_t center = maxJoy / 2;
            int32_t dev = (int32_t)n.joyLHori - center;
            int32_t dead = maxJoy * XBOX_STEER_DEADZONE_PCT / 100;
            int steer = 0;
            if (dev > dead)       steer = (int)((dev - dead) * 100 / (center - dead));
            else if (dev < -dead) steer = (int)((dev + dead) * 100 / (center - dead));
            if (steer > 100) steer = 100;
            if (steer < -100) steer = -100;
            steer *= XBOX_STEER_DIR;

            gpThr = thr;
            gpSteer = steer;
            gpRawRT = (int)n.trigRT;
            gpRawLT = (int)n.trigLT;
            gpRawLHori = (int)n.joyLHori;

            /* 按键边沿：A=急停，Start=切 NORMAL/CALIB */
            if (n.btnA && !prevA) gpReqEstop = true;
            if (n.btnStart && !prevStart) gpReqModeToggle = true;
            prevA = n.btnA;
            prevStart = n.btnStart;
        } else {
            gpThr = 0;
            gpSteer = 0;
            gpRawRT = 0;
            gpRawLT = 0;
            gpRawLHori = 32767;
            prevA = false;
            prevStart = false;
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

/* ========== 串口 ROS（UART0，115200 8N1） ========== */
static void doEstop();
/* 非阻塞发送：发送缓冲不够就丢弃，绝不阻塞主循环 */
static bool serialSend(const char *s) {
    int need = (int)strlen(s);
    if (Serial.availableForWrite() < need) return false;
    Serial.write((const uint8_t *)s, need);
    return true;
}

/* 文本行协议：
 *   C <thr> <steer>     油门/转向 -100..100（20Hz 状态流）
 *   MODE NORMAL|CALIB   切模式
 *   STOP                急停（回 CALIB 清零）
 *   PING                探活，回 $PONG
 */
static void parse_serial() {
    if (strcmp(srx_line, "PING") == 0) { serialSend("$PONG\r\n"); return; }
    if (strcmp(srx_line, "STOP") == 0) {
        doEstop();
        lastCmdMs = millis();
        serialSend("$PONG\r\n");
        return;
    }
    if (strncmp(srx_line, "MODE ", 5) == 0) {
        if (strcmp(srx_line + 5, "NORMAL") == 0) {
            thrCmd = 0; normTgt = 0;
            mode = 1;
        } else if (strcmp(srx_line + 5, "CALIB") == 0) {
            mode = 0;
        }
        rosThr = 0; rosSteer = 0;
        lastCmdMs = millis();
        lastRosMs = millis();
        serialSend("$PONG\r\n");
        return;
    }
    if (srx_line[0] == 'C' && srx_line[1] == ' ') {
        float t = 0, s = 0;
        if (sscanf(srx_line + 2, "%f %f", &t, &s) == 2) {
            rosThr   = clampf(t, -100.0f, 100.0f) / 100.0f * dmax;
            rosSteer = constrain((int32_t)roundf(s), -targetLimit, targetLimit);
            lastCmdMs = millis();
            lastRosMs = millis();
        }
        return;
    }
}

/* ========== 标定保存 ========== */
static bool calibValidateSave() {
    /* 三个值都在 80..4092（4095 是 ADC 满量程，右端贴 3.3V 轨会饱和，属正常） */
    if (calC < 80 || calC > 4092 || calL < 80 || calL > 4092 || calR < 80 || calR > 4092) {
        calMsg = "拒绝：数值超出 80..4092（断线或低位异常）";
        return false;
    }
    /* 中位必须在左右两值之间（两种方向都算对） */
    bool midBetween = (calC > calL && calC < calR) || (calC < calL && calC > calR);
    if (!midBetween) {
        calMsg = "拒绝：中位不在左右极限之间";
        return false;
    }
    /* 每侧行程 >= 150 */
    int32_t leftSpan  = abs(calC - calL);
    int32_t rightSpan = abs(calR - calC);
    if (leftSpan < 150 || rightSpan < 150) {
        calMsg = "拒绝：单侧行程 < 150";
        return false;
    }
    potL = calL; potC = calC; potR = calR;
    prefs.putInt("L", potL);
    prefs.putInt("C", potC);
    prefs.putInt("R", potR);
    if (calR > 4060 || calL > 4060) {
        calMsg = "保存成功（注意：该端接近满量程，末端分辨率下降）";
    } else {
        calMsg = "保存成功";
    }
    return true;
}

/* ========== 紧急停止 ========== */
static void doEstop() {
    mode = 0;
    thrCmd = 0;
    normTgt = 0;
}

/* ========== WebSocket 推送状态 ========== */
static void pushStatus() {
    if (wsServer.connectedClients() == 0) return;
    float err = normTgt - norm;
    char buf[512];
    snprintf(buf, sizeof(buf),
        "{\"pot\":%ld,\"potRaw\":%ld,\"norm\":%.1f,\"tgt\":%ld,\"err\":%.1f,"
        "\"spwm\":%.1f,\"dpwm\":%.1f,\"mode\":%u,\"fault\":%u,\"loopHz\":%lu,"
        "\"lastCmdMs\":%lu,\"potL\":%ld,\"potC\":%ld,\"potR\":%ld,"
        "\"calC\":%ld,\"calL\":%ld,\"calR\":%ld,\"calMsg\":\"%s\","
        "\"kp\":%.2f,\"kd\":%.3f,\"deadband\":%.1f,\"smax\":%.1f,\"dmax\":%.1f,"
        "\"smin\":%.1f,\"watchdog\":%lu,\"steerDir\":%d,\"src\":%u,\"gp\":%u,"
        "\"gpThr\":%d,\"gpSteer\":%d,\"gpRT\":%d,\"gpLT\":%d,\"gpLHori\":%d,"
        "\"centerTrim\":%.1f}",
        (long)pot, (long)potRaw, norm, (long)normTgt, err,
        steerOut, drvDuty, mode, fault, (unsigned long)loopHz,
        (unsigned long)(millis() - lastCmdMs),
        (long)potL, (long)potC, (long)potR,
        (long)calC, (long)calL, (long)calR, calMsg.c_str(),
        kp, kd, deadband, smax, dmax, smin, (unsigned long)watchdogMs, (int)steerDir,
        ctrlSrc, gpConnected ? 1u : 0u,
        gpThr, gpSteer, gpRawRT, gpRawLT, gpRawLHori,
        centerTrim);
    wsServer.broadcastTXT(buf);
}

/* 鲁棒 JSON 数字提取：找 key，跳过 key 本身、冒号、空格，再读数字 */
static float getNumAfter(const String &s, const char *key) {
    int i = s.indexOf(key);
    if (i < 0) return NAN;
    i += (int)strlen(key);
    while (i < (int)s.length() && (s[i] == ' ' || s[i] == ':' || s[i] == '\t')) i++;
    return atof(s.c_str() + i);
}

/* ========== WebSocket 消息处理 ========== */
static void wsHandle(uint8_t *payload, size_t len) {
    /* 极简 JSON 解析：找关键字后面的数字 */
    String s = "";
    for (size_t i = 0; i < len; i++) s += (char)payload[i];

    /* 注意：不在这里往 TCP 回显（原来每 50ms 写一次 TCP，TCP 对端不收会阻塞主循环导致卡死） */

    /* {"type":"cmd","thr":..,"steer":..} */
    if (s.indexOf("\"type\":\"cmd\"") >= 0) {
        float thrF   = getNumAfter(s, "\"thr\":");
        float steerF = getNumAfter(s, "\"steer\":");
        int thr   = isnan(thrF)   ? 0 : (int)thrF;
        int steer = isnan(steerF) ? 0 : (int)steerF;
        if (thr != 0 || steer != 0) {
            /* 非零指令：手机接管控制权 */
            thrCmd  = (float)clampf((float)thr,   -100.0f, 100.0f) / 100.0f * dmax;
            normTgt = constrain(steer, -targetLimit, targetLimit);
            lastCmdMs = millis();
            lastManualMs = lastCmdMs;
            ctrlSrc = 1;
        } else if (ctrlSrc == 1) {
            /* 手机松手回零：只清自己的输出，不干扰手柄/ROS */
            thrCmd = 0;
            normTgt = 0;
        }
        return;
    }

    /* {"type":"stop"} */
    if (s.indexOf("\"type\":\"stop\"") >= 0) {
        doEstop();
        lastCmdMs = millis();
        lastManualMs = lastCmdMs;
        ctrlSrc = 1;
        return;
    }

    /* {"type":"mode","mode":0|1} */
    if (s.indexOf("\"type\":\"mode\"") >= 0) {
        float mf = getNumAfter(s, "\"mode\":");
        int m = isnan(mf) ? 0 : (int)mf;
        if (m == 1) {
            /* 进入 NORMAL 前清零，防 CALIB 期间攒的旧指令冲出 */
            thrCmd = 0;
            normTgt = 0;
        }
        mode = m ? 1 : 0;
        lastCmdMs = millis();
        ctrlSrc = 1;
        return;
    }

    /* {"type":"calib","step":"C|L|R"} */
    if (s.indexOf("\"type\":\"calib\"") >= 0) {
        if (s.indexOf("\"C\"") >= 0)      calC = pot;
        else if (s.indexOf("\"L\"") >= 0) calL = pot;
        else if (s.indexOf("\"R\"") >= 0) calR = pot;
        calMsg = "已记录";
        return;
    }

    /* {"type":"calib_save"} */
    if (s.indexOf("\"type\":\"calib_save\"") >= 0) {
        calibValidateSave();
        return;
    }

    /* {"type":"param","kp":..,"deadband":..,"smax":..,"dmax":..,"smin":..,"watchdog":..} */
    if (s.indexOf("\"type\":\"param\"") >= 0) {
        float v;
        v = getNumAfter(s, "\"kp\":");         if (!isnan(v)) kp       = clampf(v, 0.0f, 3.0f);
        v = getNumAfter(s, "\"kd\":");         if (!isnan(v)) kd       = clampf(v, 0.0f, 0.5f);
        v = getNumAfter(s, "\"deadband\":");   if (!isnan(v)) deadband = clampf(v, 0.0f, 15.0f);
        v = getNumAfter(s, "\"smax\":");       if (!isnan(v)) smax     = clampf(v, 5.0f, 100.0f);
        v = getNumAfter(s, "\"dmax\":");       if (!isnan(v)) dmax     = clampf(v, 5.0f, 100.0f);
        v = getNumAfter(s, "\"smin\":");       if (!isnan(v)) smin     = clampf(v, 0.0f, 30.0f);
        v = getNumAfter(s, "\"watchdog\":");   if (!isnan(v)) watchdogMs = (uint32_t)clampf(v, 100.0f, 2000.0f);
        v = getNumAfter(s, "\"steerDir\":");   if (!isnan(v)) steerDir  = (v < 0) ? -1 : 1;
        v = getNumAfter(s, "\"centerTrim\":");
        if (!isnan(v)) {
            centerTrim = clampf(v, -5.0f, 5.0f);
            errI = 0;                     /* 改中位微调后积分清零，防残留顶偏 */
            prefs.putFloat("ctr", centerTrim);
        }
        /* 存 Flash */
        prefs.putFloat("kp", kp);
        prefs.putFloat("kd", kd);
        prefs.putFloat("db", deadband);
        prefs.putFloat("sm", smax);
        prefs.putFloat("dm", dmax);
        prefs.putFloat("si", smin);
        prefs.putUInt("wd", (uint32_t)watchdogMs);
        prefs.putChar("sdir", steerDir);
        return;
    }
}

static void wsEvent(uint8_t num, WStype_t type, uint8_t *payload, size_t length) {
    (void)num;
    if (type == WStype_TEXT) { wsHandle(payload, length); return; }
    if (type == WStype_DISCONNECTED) {
        /* 手机断开：立即清零输出，不等 400ms 看门狗；只清 web 控制源，不动其他源 */
        if (ctrlSrc == 1) { thrCmd = 0; normTgt = 0; ctrlSrc = 0; lastManualMs = 0; }
    }
}

/* 非阻塞 TCP 发送：发送缓冲不够就丢弃，绝不阻塞主循环 */
static bool tcpSend(const char *s) {
    if (!client.connected()) return false;
    int need = (int)strlen(s);
    if (client.availableForWrite() < need) return false;
    client.print(s);
    return true;
}

/* ========== TCP 旧指令解析（保留兼容） ========== */
static void parse_tcp() {
    if (strcmp(rx_line, "PING") == 0) { tcpSend("$PONG\r\n"); return; }

    if (strcmp(rx_line, "STOP") == 0) {
        doEstop();
        tcpSend("$PONG\r\n");
        return;
    }

    if (strncmp(rx_line, "MODE ", 5) == 0) {
        if (strcmp(rx_line + 5, "NORMAL") == 0) {
            thrCmd = 0; normTgt = 0;   /* 进 NORMAL 清零 */
            mode = 1;
        } else if (strcmp(rx_line + 5, "CALIB") == 0) {
            mode = 0;
        }
        lastCmdMs = millis();
        lastManualMs = lastCmdMs;
        ctrlSrc = 2;
        tcpSend("$PONG\r\n");
        return;
    }

    /* SET_TGT <原始ADC> -> 转归一化 */
    if (strncmp(rx_line, "SET_TGT ", 8) == 0) {
        int32_t raw = atoi(rx_line + 8);
        normTgt = (int32_t)roundf(potToNorm(raw));
        normTgt = constrain(normTgt, -targetLimit, targetLimit);
        lastCmdMs = millis();
        lastManualMs = lastCmdMs;
        ctrlSrc = 2;
        return;
    }

    /* SET_STEER <-90..90> */
    if (strncmp(rx_line, "SET_STEER ", 10) == 0) {
        normTgt = (int32_t)clampf(atof(rx_line + 10), -100.0f, 100.0f);
        normTgt = constrain(normTgt, -targetLimit, targetLimit);
        lastCmdMs = millis();
        lastManualMs = lastCmdMs;
        ctrlSrc = 2;
        return;
    }

    /* SET_DRV <占空比%> */
    if (strncmp(rx_line, "SET_DRV ", 8) == 0) {
        thrCmd = clampf(atof(rx_line + 8), -dmax, dmax);
        lastCmdMs = millis();
        lastManualMs = lastCmdMs;
        ctrlSrc = 2;
        return;
    }

    /* POT_L/C/R <值>：改完存 Flash */
    if (strncmp(rx_line, "POT_L ", 6) == 0) {
        potL = atoi(rx_line + 6); prefs.putInt("L", potL); return;
    }
    if (strncmp(rx_line, "POT_C ", 6) == 0) {
        potC = atoi(rx_line + 6); prefs.putInt("C", potC); return;
    }
    if (strncmp(rx_line, "POT_R ", 6) == 0) {
        potR = atoi(rx_line + 6); prefs.putInt("R", potR); return;
    }
}

/* ========== 三页 UI（任务书原文，勿改字段） ========== */
static const char HTML_PAGE[] PROGMEM = R"HTML(
<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>童车</title><style>
*{box-sizing:border-box;margin:0;padding:0;-webkit-tap-highlight-color:transparent}
body{font-family:sans-serif;background:#141a24;color:#e8edf5;padding:12px;max-width:430px;margin:0 auto;font-size:14px}
.top{display:flex;justify-content:space-between;align-items:center;margin-bottom:10px}
.title{font-weight:700;font-size:17px}
.badge{font-size:11px;padding:3px 9px;border-radius:99px;background:#2f7fd0;color:#fff;margin-left:4px}
.badge.warn{background:#c60}.badge.off{background:#a33}
.card{background:#1d2635;border:1px solid #2c3a4f;border-radius:14px;padding:12px;margin-bottom:10px}
.lab{font-size:12px;color:#93a3ba}.big{font-size:26px;font-weight:700}
.row{display:flex;gap:8px}.row>*{flex:1}
.btn{border:1px solid #2c3a4f;background:#1d2635;color:#e8edf5;border-radius:11px;padding:11px 10px;font-size:14px}
.btn.pri{background:#2f7fd0;color:#fff;border-color:transparent;font-weight:700}
.btn:disabled{opacity:.4}
.tabs{display:flex;gap:6px;margin-bottom:10px}
.tab{flex:1;padding:11px 0;text-align:center;border-radius:13px;border:1px solid #2c3a4f;background:#1d2635;color:#93a3ba;font-size:15px}
.tab.on{background:#2f7fd0;color:#fff;font-weight:700;border-color:transparent}
.page{display:none}.page.on{display:block}
.step{display:flex;align-items:center;gap:8px;padding:9px 0;border-bottom:1px solid #2c3a4f}
.step:last-child{border-bottom:none}
.step .s1{flex:1}
.dot{width:24px;height:24px;border-radius:50%;border:2px solid #2c3a4f;display:flex;align-items:center;justify-content:center;font-size:12px;flex:0 0 24px}
.step.done .dot{background:#2f7fd0;border-color:transparent}
.kv{display:flex;justify-content:space-between;align-items:center;padding:8px 0;border-bottom:1px solid #2c3a4f}
.kv:last-child{border-bottom:none}.kv b{font-size:16px}
.note{font-size:12px;color:#93a3ba;line-height:1.6}
</style></head><body>
<div class="top"><span class="title">童车</span>
<span><span class="badge warn" id="modeBadge">CALIB</span><span class="badge off" id="connBadge">未连接</span></span></div>
<div class="tabs"><div class="tab on" data-tab="cal">方向标定</div><div class="tab" data-tab="gp">手柄状态</div></div>

<div class="page on" id="page-cal">
 <div class="card"><div class="lab">当前电位器读数（实时）</div><div class="big" id="potVal">-</div>
  <div class="note">生效标定 左 <b id="curL">-</b> · 中 <b id="curC">-</b> · 右 <b id="curR">-</b></div></div>
 <div class="card" id="steps"></div>
 <div class="row"><button class="btn" id="calReset">重来</button>
  <button class="btn pri" id="calSave" disabled>保存标定</button></div>
 <p class="note" id="calMsg" style="margin-top:8px"></p>
 <div class="card" style="margin-top:10px"><div class="lab">中位微调（回中偏左就加大，偏右就减小）</div>
  <div class="row" style="align-items:center;margin-top:8px">
   <button class="btn" id="trimM5">- 0.5</button>
   <button class="btn" id="trimM1">- 0.1</button>
   <div style="text-align:center"><span class="big" id="trimVal">0.0</span><span class="lab"> %</span></div>
   <button class="btn" id="trimP1">+ 0.1</button>
   <button class="btn" id="trimP5">+ 0.5</button></div></div>
 <p class="note">进入本页自动切 CALIB 断输出。步骤：车轮摆直记中位，再手动打满左、打满右，保存到 Flash。</p>
</div>

<div class="page" id="page-gp">
 <div class="card">
  <div class="kv"><span class="lab">手柄连接</span><b id="gpConn">-</b></div>
  <div class="kv"><span class="lab">当前控制源</span><b id="gpSrc">-</b></div>
  <div class="kv"><span class="lab">油门 RT / LT</span><b id="gpTrig">-</b></div>
  <div class="kv"><span class="lab">左摇杆转向</span><b id="gpSteer">-</b></div>
  <div class="kv"><span class="lab">转向误差</span><b id="gpErr">-</b></div>
 </div>
 <div class="card"><div class="lab">操作说明</div>
  <p class="note">RT 前进 / LT 倒车；左摇杆左右转向，松杆自动回中。<br>
  Start（≡）切换 NORMAL / CALIB，A 键急停。<br>
  上电默认 CALIB 不出力，需切 NORMAL 才能行驶。</p></div>
</div>

<script>
const $=id=>document.getElementById(id);
let ws=null,mode=0,trim=0,loaded=false;
function send(o){if(ws&&ws.readyState===1)ws.send(JSON.stringify(o))}
function connect(){ws=new WebSocket('ws://'+location.hostname+':81/');
 ws.onopen=()=>{$('connBadge').textContent='已连接';$('connBadge').className='badge'};
 ws.onclose=()=>{$('connBadge').textContent='断开重连中';$('connBadge').className='badge off';setTimeout(connect,1000)};
 ws.onmessage=e=>{try{render(JSON.parse(e.data))}catch(_){}};}
connect();
document.querySelectorAll('.tab').forEach(t=>t.onclick=()=>{
 document.querySelectorAll('.tab').forEach(x=>x.classList.toggle('on',x===t));
 document.querySelectorAll('.page').forEach(p=>p.classList.toggle('on',p.id==='page-'+t.dataset.tab));
 if(t.dataset.tab==='cal')send({type:'mode',mode:0});});

const calSteps=[['C','中位','车轮摆直，点记录'],['L','左极限','手动打满左，点记录'],['R','右极限','手动打满右，点记录']];
let cal={C:-1,L:-1,R:-1};
function renderSteps(){
 $('steps').innerHTML=calSteps.map(s=>
  `<div class="step ${cal[s[0]]>=0?'done':''}"><div class="dot">${cal[s[0]]>=0?'✓':''}</div>
   <div class="s1"><b>${s[1]}</b><div class="note">${s[2]}</div></div>
   <b>${cal[s[0]]>=0?cal[s[0]]:'—'}</b>
   <button class="btn pri" onclick="send({type:'calib',step:'${s[0]}'})">记录</button></div>`).join('');
 $('calSave').disabled=!(cal.C>=0&&cal.L>=0&&cal.R>=0);}
$('calReset').onclick=()=>{cal={C:-1,L:-1,R:-1};renderSteps()};
$('calSave').onclick=()=>send({type:'calib_save'});
function setTrim(v){trim=Math.max(-5,Math.min(5,Math.round(v*10)/10));
 $('trimVal').textContent=trim.toFixed(1);send({type:'param',centerTrim:trim})}
$('trimM5').onclick=()=>setTrim(trim-0.5);
$('trimM1').onclick=()=>setTrim(trim-0.1);
$('trimP1').onclick=()=>setTrim(trim+0.1);
$('trimP5').onclick=()=>setTrim(trim+0.5);
renderSteps();
const SRC=['无','手机','TCP','手柄','ROS'];
function render(s){
 mode=s.mode;
 $('modeBadge').textContent=s.mode?'NORMAL':'CALIB';
 $('modeBadge').className='badge'+(s.mode?'':' warn');
 $('potVal').textContent=s.pot;
 $('curL').textContent=s.potL;$('curC').textContent=s.potC;$('curR').textContent=s.potR;
 if(s.calC!==cal.C||s.calL!==cal.L||s.calR!==cal.R){cal={C:s.calC,L:s.calL,R:s.calR};renderSteps()}
 $('calMsg').textContent=s.calMsg||'';
 if(!loaded){loaded=true;trim=s.centerTrim||0;$('trimVal').textContent=trim.toFixed(1)}
 $('gpConn').textContent=s.gp?'已连接':'未连接';
 $('gpSrc').textContent=SRC[s.src]||'无';
 $('gpTrig').textContent='RT '+s.gpRT+' / LT '+s.gpLT;
 $('gpSteer').textContent=s.gpSteer+'（原始 '+s.gpLHori+'）';
 $('gpErr').textContent=Math.round(s.err)+'%';
}
</script></body></html>
)HTML";

/* ========== setup ========== */
void setup() {
    /* PWM */
    ledcAttach(PIN_DRV_P1, 10000, 10);
    ledcAttach(PIN_DRV_P2, 10000, 10);
    ledcAttach(PIN_STR_P1, 10000, 10);
    ledcAttach(PIN_STR_P2, 10000, 10);

    pinMode(PIN_DRV_EN, OUTPUT);
    pinMode(PIN_STR_EN, OUTPUT);
    digitalWrite(PIN_DRV_EN, LOW);
    digitalWrite(PIN_STR_EN, LOW);

    analogReadResolution(12);

    /* 串口 ROS（UART0 / USB CH340，115200 8N1） */
    Serial.setTxBufferSize(1024);
    Serial.begin(115200);

    /* 仪表屏串口（UART2） */
    Serial2.begin(115200, SERIAL_8N1, DASH_RX, DASH_TX);

    /* 从 Flash 读标定与参数 */
    prefs.begin("car", false);
    potL = prefs.getInt("L", DEF_POT_L);
    potC = prefs.getInt("C", DEF_POT_C);
    potR = prefs.getInt("R", DEF_POT_R);

    /* 参数版本号：pv!=5 时强制重置控制参数为新默认（保留 L/C/R 标定与中位微调） */
    centerTrim = prefs.getFloat("ctr", 0.0f);
    centerTrim = clampf(centerTrim, -5.0f, 5.0f);
    uint8_t pv = prefs.getUChar("pv", 0);
    if (pv != 4) {
        kp       = 1.6f;
        kd       = 0.03f;
        deadband = 1.0f;
        smax     = 100.0f;
        dmax     = 100.0f;
        smin     = 32.0f;
        watchdogMs = 400;
        prefs.putFloat("kp", kp);
        prefs.putFloat("kd", kd);
        prefs.putFloat("db", deadband);
        prefs.putFloat("sm", smax);
        prefs.putFloat("dm", dmax);
        prefs.putFloat("si", smin);
        prefs.putUInt("wd", watchdogMs);
        steerDir = -1;
        prefs.putChar("sdir", steerDir);
        prefs.putUChar("pv", 4);
    } else {
        kp         = prefs.getFloat("kp", 1.6f);
        kd         = prefs.getFloat("kd", 0.03f);
        deadband   = prefs.getFloat("db", 1.0f);
        smax       = prefs.getFloat("sm", 100.0f);
        dmax       = prefs.getFloat("dm", 100.0f);
        smin       = prefs.getFloat("si", 32.0f);
        watchdogMs = prefs.getUInt("wd", 400);
        steerDir   = prefs.getChar("sdir", -1);
        if (steerDir >= 0) steerDir = 1; else steerDir = -1;
    }

    /* WiFi AP */
    WiFi.setSleep(false);               /* 关省电，降低延迟与掉线概率 */
    WiFi.softAP("CarBridge", "12345678");
    server.begin();

    /* HTTP 页面 */
    web.on("/", [](){ web.send_P(200, "text/html", HTML_PAGE); });
    web.begin();

    /* WebSocket */
    wsServer.begin();
    wsServer.onEvent(wsEvent);
    /* 心跳：10s ping 一次，2s 无 pong 超时，连续 2 次清理死连接 */
    wsServer.enableHeartbeat(10000, 2000, 2);

    lastCmdMs = millis();
    hzWindowStart = millis();

    /* Xbox 手柄 BLE 任务：放独立任务，扫描/连接阻塞不影响主循环与看门狗 */
    xTaskCreatePinnedToCore(xboxTask, "xbox", 12288, NULL, 1, NULL, 0);

    /* 任务看门狗兜底：主循环被任何阻塞调用卡住超过 1s 自动重启。
     * 重启后默认 CALIB、EN 拉低、PWM=0，车 1s 内一定停得下来。 */
    {
        esp_task_wdt_config_t wcfg = { 1000, 1, true };
        esp_task_wdt_reconfigure(&wcfg);
        enableLoopWDT();
    }
}

/* ========== loop ========== */
void loop() {
    /* ===== TCP 接收 ===== */
    if (!client.connected()) {
        if (server.hasClient()) {
            client = server.accept();
            client.setNoDelay(true);
            tcpSend("$BOOT esp32 v4 ready\r\n");
        }
    } else {
        while (client.available()) {
            char c = client.read();
            if (c == '\n' || c == '\r') {
                if (rx_idx > 0) {
                    rx_line[rx_idx] = 0;
                    parse_tcp();
                    rx_idx = 0;
                }
            } else if (rx_idx < sizeof(rx_line) - 1) {
                rx_line[rx_idx++] = c;
            }
        }
    }

    /* ===== 串口 ROS 接收 ===== */
    while (Serial.available()) {
        char c = (char)Serial.read();
        if (c == '\n' || c == '\r') {
            if (srx_idx > 0) {
                srx_line[srx_idx] = 0;
                parse_serial();
                srx_idx = 0;
            }
        } else if (srx_idx < sizeof(srx_line) - 1) {
            srx_line[srx_idx++] = c;
        }
    }

    /* ===== ADC 16 次平均 + 4 次滑动窗口 ===== */
    static uint32_t pot_hist[4] = {0,0,0,0};
    static uint8_t  pot_idx = 0;
    uint32_t sum = 0;
    for (int i = 0; i < 16; i++) sum += analogRead(PIN_POT);
    potRaw = (int32_t)(sum / 16);
    pot_hist[pot_idx] = sum / 16;
    pot_idx = (pot_idx + 1) & 3;
    uint32_t wsum = 0;
    for (int i = 0; i < 4; i++) wsum += pot_hist[i];
    pot = (int32_t)(wsum / 4);

    norm = potToNorm(pot);

    /* 故障：只判低位断线。高位 4095 是电位器右端贴 3.3V 轨的正常饱和，不能判故障 */
    fault = (pot < 10) ? 1 : 0;

    /* ===== 手柄指令接入（手动源） ===== */
    uint32_t now = millis();
    if (gpReqEstop) {
        gpReqEstop = false;
        doEstop();
        lastCmdMs = now;
        lastManualMs = now;
    }
    if (gpReqModeToggle) {
        gpReqModeToggle = false;
        if (mode == 0) { thrCmd = 0; normTgt = 0; mode = 1; }
        else mode = 0;
        lastCmdMs = now;
    }
    if (gpConnected) {
        if (gpThr != 0 || gpSteer != 0) {
            thrCmd  = (float)gpThr / 100.0f * dmax;
            normTgt = constrain(gpSteer, -targetLimit, targetLimit);
            lastCmdMs = now;
            lastManualMs = now;
            ctrlSrc = 3;
        } else if (ctrlSrc == 3) {
            /* 手柄松杆回中：清掉手柄输出，不干扰手机 */
            thrCmd = 0;
            normTgt = 0;
        }
    } else if (ctrlSrc == 3) {
        /* 手柄断开：立即清零 */
        thrCmd = 0;
        normTgt = 0;
        ctrlSrc = 0;
    }

    /* ===== 控制权仲裁：手动（手机/TCP/手柄）> ROS 串口；都超时则清零 ===== */
    {
        bool manualOn = (lastManualMs != 0) && (now - lastManualMs <= watchdogMs);
        bool rosOn    = (lastRosMs != 0) && (now - lastRosMs <= watchdogMs);
        if (manualOn) {
            /* 手动源已直接写入 thrCmd/normTgt，这里不覆盖 */
        } else if (rosOn) {
            thrCmd  = rosThr;
            normTgt = rosSteer;
            ctrlSrc = 4;
        } else {
            thrCmd  = 0;
            normTgt = 0;
            ctrlSrc = 0;
        }
    }

    /* ===== 控制输出 ===== */
    float err = (float)normTgt - norm;

    if (fault) {
        digitalWrite(PIN_DRV_EN, LOW);
        digitalWrite(PIN_STR_EN, LOW);
        drive_pwm(0); steer_pwm(0);
        drvDuty = 0; steerOut = 0; errI = 0;
    } else if (mode == 0) {
        /* CALIB：不输出 */
        digitalWrite(PIN_DRV_EN, LOW);
        digitalWrite(PIN_STR_EN, LOW);
        drive_pwm(0); steer_pwm(0);
        drvDuty = 0; steerOut = 0; errI = 0;
    } else {
        digitalWrite(PIN_DRV_EN, HIGH);
        digitalWrite(PIN_STR_EN, HIGH);

        /* 驱动：thrCmd 已是 % 单位（web thr/100*dmax 或 TCP SET_DRV） */
        drvDuty = thrCmd;
        drive_pwm((float)drvDir * drvDuty);   /* 方向参数：修正油门接线相反 */

        /* 转向 PD+I 闭环（归一化 -100..100） */
        {
            uint32_t cnow = millis();
            if (prevCtrlMs == 0) { prevNorm = norm; prevCtrlMs = cnow; }
            float dt = (float)(cnow - prevCtrlMs) / 1000.0f;
            if (dt < 0.001f) dt = 0.001f;
            if (dt > 0.050f) dt = 0.050f;
            float normVelRaw = (norm - prevNorm) / dt; /* 实际位置变化速度 %/s */
            normVelFilt += 0.3f * (normVelRaw - normVelFilt); /* 低通，压电位器噪声 */
            float normVel = normVelFilt;
            prevNorm = norm;
            prevCtrlMs = cnow;

            if (cnow < stallCutUntil) {
                /* 堵转短时断输出，到时自动重试（不永久锁死） */
                steerOut = 0;
                stallSinceMs = 0;
            } else if (fabsf(err) < deadband) {
                /* 到位：断电（稳定版） */
                steerOut = 0;
                errI = 0;
                stallSinceMs = 0;
            } else {
                errI = 0;
                /* PD：P 管跟随，D 对实际速度刹车，防过冲 */
                float u = kp * err - kd * normVel + smin * tanhf(err / 3.0f);
                if (u >  smax) u =  smax;
                if (u < -smax) u = -smax;
                steerOut = u;

                /* 堵转保护：输出不小且位置 800ms 几乎不动 -> 断输出 300ms 后自动重试 */
                if (fabsf(steerOut) > smin * 0.8f && fabsf(err) > 5.0f) {
                    if (stallSinceMs == 0) {
                        stallSinceMs = cnow;
                        stallNormRef = norm;
                    } else if (cnow - stallSinceMs > 800) {
                        if (fabsf(norm - stallNormRef) < 0.8f) {
                            stallCutUntil = cnow + 300;
                        }
                        stallSinceMs = 0;
                    }
                } else {
                    stallSinceMs = 0;
                }
            }
        }
        steer_pwm((float)steerDir * steerOut);   /* 方向参数：修正电机/电位器接线相反 */
    }

    /* ===== 循环频率统计 ===== */
    loopCount++;
    if (now - hzWindowStart >= 1000) {
        loopHz = loopCount;
        loopCount = 0;
        hzWindowStart = now;
    }

    /* ===== 仪表屏刷新（50ms 一帧） ===== */
    dashUpdate();

    /* ===== WebSocket 状态推送（每 200ms，页面只做展示） ===== */
    static uint32_t lastPush = 0;
    if (now - lastPush >= 200) {
        lastPush = now;
        pushStatus();
    }

    /* ===== TCP 周期遥测（500ms，保持兼容） ===== */
    static uint32_t lastTcp = 0;
    static uint32_t tcpStuckSince = 0;   /* TCP 对端不收数据持续计时 */
    if (client.connected()) {
        if (now - lastTcp >= 500) {
            lastTcp = now;
            char tbuf[160];
            snprintf(tbuf, sizeof(tbuf),
                "$POT=%ld,NORM=%.1f,ERR=%.1f,MODE=%u,DPWM=%.1f,SPWM=%.1f,OK=%u\r\n",
                (long)pot, norm, err, mode, drvDuty, steerOut, fault ? 0 : 1);
            if (!tcpSend(tbuf)) {
                /* 发送缓冲一直满：对端可能已掉线，超过 3s 主动断开，防止拖死主循环 */
                if (tcpStuckSince == 0) tcpStuckSince = now;
                else if (now - tcpStuckSince > 3000) { client.stop(); tcpStuckSince = 0; }
            } else {
                tcpStuckSince = 0;
            }
        }
    } else {
        tcpStuckSince = 0;
    }

    /* ===== 串口 ROS 状态回传（200ms，非阻塞） ===== */
    static uint32_t lastSerial = 0;
    if (now - lastSerial >= 200) {
        lastSerial = now;
        char sbuf[180];
        snprintf(sbuf, sizeof(sbuf),
            "$POT=%ld,NORM=%.1f,ERR=%.1f,TGT=%ld,MODE=%u,DPWM=%.1f,SPWM=%.1f,FAULT=%u,SRC=%u,GP=%u\r\n",
            (long)pot, norm, err, (long)normTgt, mode, drvDuty, steerOut, fault,
            ctrlSrc, gpConnected ? 1u : 0u);
        serialSend(sbuf);
    }

    wsServer.loop();
    web.handleClient();
    delay(1);
}
