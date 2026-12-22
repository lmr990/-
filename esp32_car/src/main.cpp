/**
 * ESP32 童车控制固件 v4
 * - WiFi AP: CarBridge / 12345678
 * - HTTP:80   三页手机控制 UI（控制/标定/调试）
 * - WS:81    WebSocket 实时状态 + 指令
 * - TCP:23   旧上位机兼容（PING/STOP/MODE/SET_TGT/SET_DRV/POT_x）
 * - 转向归一化（-100..100）P 闭环、死区、最小输出克服静摩擦
 * - 失联看门狗（手机锁屏/断网自动停车）
 * - 标定值与参数存 Flash（Preferences 命名空间 "car"）
 */
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <Preferences.h>
#include <esp_adc_cal.h>

/* ========== 引脚（任务书锁定，勿改） ========== */
#define PIN_POT     34
#define PIN_DRV_P1  25
#define PIN_DRV_P2  26
#define PIN_STR_P1  27
#define PIN_STR_P2  14
#define PIN_DRV_EN  12
#define PIN_STR_EN  13

/* ========== 默认参数（Flash 无数据时使用） ========== */
#define DEF_POT_L   2613
#define DEF_POT_C   3521
#define DEF_POT_R   4095

/* ========== 运行时状态 ========== */
static int32_t potL = DEF_POT_L, potC = DEF_POT_C, potR = DEF_POT_R;
static float   kp         = 0.9f;      /* P 增益 */
static float   kd         = 0.06f;     /* D 增益（输出% / (位置%/秒)） */
static float   deadband   = 1.5f;      /* 死区 % */
static float   smax       = 65.0f;     /* 转向最大输出 % */
static float   dmax       = 40.0f;     /* 驱动最大输出 % */
static float   smin       = 22.0f;     /* 转向最小有效输出 %（克服静摩擦） */
static int32_t targetLimit = 90;       /* 目标归一化限幅（不许到 ±100 标定极限） */
static int8_t   steerDir = -1;         /* 转向输出方向：+1 正相，-1 反相（电机接线方向） */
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
static bool     stallLocked = false;   /* 堵转锁定中 */
static int32_t  stallLockTgt = 0;      /* 锁定时目标值 */

/* 看门狗与控制源 */
static uint32_t lastCmdMs = 0;         /* millis() 时基 */
static uint8_t  ctrlSrc   = 0;         /* 0=none 1=web 2=tcp */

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

/* ========== 工具函数 ========== */
static float clampf(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

/* 电位器读数 -> 归一化 -100..100（三点分段，兼容两种接线方向） */
static float potToNorm(int32_t p) {
    float mid = (float)potC;
    float leftExt = (float)potL;   // 映射到 -100 的位置
    float rightExt = (float)potR;  // 映射到 +100 的位置
    float f = (float)p;
    if (f <= mid) {
        /* 落在数值小于中点的一侧 */
        if (leftExt <= mid) {
            /* 左侧 */
            return clampf((f - mid) / (mid - leftExt) * 100.0f, -100.0f, 100.0f);
        } else {
            /* 左侧极值在中点上方（反向接线），数值小的一侧是右极限 */
            return clampf((f - mid) / (mid - rightExt) * 100.0f, -100.0f, 100.0f);
        }
    } else {
        if (rightExt >= mid) {
            return clampf((f - mid) / (rightExt - mid) * 100.0f, -100.0f, 100.0f);
        } else {
            return clampf((f - mid) / (leftExt - mid) * 100.0f, -100.0f, 100.0f);
        }
    }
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
        "\"smin\":%.1f,\"watchdog\":%lu,\"steerDir\":%d}",
        (long)pot, (long)potRaw, norm, (long)normTgt, err,
        steerOut, drvDuty, mode, fault, (unsigned long)loopHz,
        (unsigned long)(millis() - lastCmdMs),
        (long)potL, (long)potC, (long)potR,
        (long)calC, (long)calL, (long)calR, calMsg.c_str(),
        kp, kd, deadband, smax, dmax, smin, (unsigned long)watchdogMs, (int)steerDir);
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

    /* 调试：把原始报文回显到 TCP 上位机 */
    if (client.connected()) client.println(String("$WSIN: ") + s);

    /* {"type":"cmd","thr":..,"steer":..} */
    if (s.indexOf("\"type\":\"cmd\"") >= 0) {
        float thrF   = getNumAfter(s, "\"thr\":");
        float steerF = getNumAfter(s, "\"steer\":");
        int thr   = isnan(thrF)   ? 0 : (int)thrF;
        int steer = isnan(steerF) ? 0 : (int)steerF;
        thrCmd   = (float)clampf((float)thr,   -100.0f, 100.0f) / 100.0f * dmax;
        normTgt  = constrain(steer, -targetLimit, targetLimit);
        /* 非零指令才更新控制源与时间戳（零指令不抢 TCP） */
        if (thr != 0 || steer != 0) {
            lastCmdMs = millis();
            ctrlSrc = 1;
        }
        return;
    }

    /* {"type":"stop"} */
    if (s.indexOf("\"type\":\"stop\"") >= 0) {
        doEstop();
        lastCmdMs = millis();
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
    if (type == WStype_TEXT) wsHandle(payload, length);
}

/* ========== TCP 旧指令解析（保留兼容） ========== */
static void parse_tcp() {
    if (strcmp(rx_line, "PING") == 0) { client.println("$PONG"); return; }

    if (strcmp(rx_line, "STOP") == 0) {
        doEstop();
        client.println("$PONG");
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
        ctrlSrc = 2;
        client.println("$PONG");
        return;
    }

    /* SET_TGT <原始ADC> -> 转归一化 */
    if (strncmp(rx_line, "SET_TGT ", 8) == 0) {
        int32_t raw = atoi(rx_line + 8);
        normTgt = (int32_t)roundf(potToNorm(raw));
        normTgt = constrain(normTgt, -targetLimit, targetLimit);
        lastCmdMs = millis();
        ctrlSrc = 2;
        return;
    }

    /* SET_STEER <-90..90> */
    if (strncmp(rx_line, "SET_STEER ", 10) == 0) {
        normTgt = (int32_t)clampf(atof(rx_line + 10), -100.0f, 100.0f);
        normTgt = constrain(normTgt, -targetLimit, targetLimit);
        lastCmdMs = millis();
        ctrlSrc = 2;
        return;
    }

    /* SET_DRV <占空比%> */
    if (strncmp(rx_line, "SET_DRV ", 8) == 0) {
        thrCmd = clampf(atof(rx_line + 8), -dmax, dmax);
        lastCmdMs = millis();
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
<title>童车控制</title><style>
*{box-sizing:border-box;margin:0;padding:0;-webkit-tap-highlight-color:transparent}
body{font-family:sans-serif;background:#141a24;color:#e8edf5;padding:12px;max-width:430px;margin:0 auto}
.top{display:flex;justify-content:space-between;align-items:center;margin-bottom:10px}
.title{font-weight:700;font-size:17px}
.badge{font-size:11px;padding:3px 9px;border-radius:99px;background:#2f7fd0;color:#fff}
.badge.warn{background:#c60}.badge.off{background:#a33}
.card{background:#1d2635;border:1px solid #2c3a4f;border-radius:16px;padding:12px;margin-bottom:10px}
.row{display:flex;gap:10px}.lab{font-size:12px;color:#93a3ba}
.big{font-size:26px;font-weight:700}
.page{display:none;min-height:480px}.page.on{display:block}
.drive{display:flex;gap:12px}.thr{flex:0 0 96px;text-align:center;display:flex;flex-direction:column;align-items:center}
.main{flex:1;display:flex;flex-direction:column;gap:10px;min-width:0}
.slider{position:relative;border-radius:29px;background:#141a24;border:1px solid #2c3a4f;touch-action:none}
.slider.h{height:58px;margin:6px 0 2px}.slider.v{width:58px;height:300px;margin:6px 0}
.slider .dead{position:absolute;background:#2c3a4f;opacity:.7;border-radius:6px}
.slider.h .dead{left:47%;width:6%;top:6px;bottom:6px}
.slider.v .dead{top:47%;height:6%;left:6px;right:6px}
.slider .fill{position:absolute;background:#2f7fd0;opacity:.45;border-radius:4px}
.slider.h .fill{top:50%;height:8px;margin-top:-4px}
.slider.v .fill{left:50%;width:8px;margin-left:-4px}
.slider .centerline{position:absolute;background:#93a3ba;opacity:.6}
.slider.h .centerline{left:50%;top:8px;bottom:8px;width:2px;margin-left:-1px}
.slider.v .centerline{top:50%;left:8px;right:8px;height:2px;margin-top:-1px}
.slider .thumb{position:absolute;width:46px;height:46px;border-radius:50%;background:#2f7fd0;
 border:3px solid #1d2635;transform:translate(-50%,-50%);display:flex;align-items:center;
 justify-content:center;color:#fff;font-weight:700;font-size:13px;z-index:2}
.slider.h .thumb{top:50%}.slider.v .thumb{left:50%}
.slider .act{position:absolute;top:50%;width:18px;height:18px;border-radius:50%;background:#e8a13a;
 border:3px solid #1d2635;transform:translate(-50%,-50%);z-index:1}
.btn{border:1px solid #2c3a4f;background:#1d2635;color:#e8edf5;border-radius:12px;
 padding:11px 14px;font-size:14px}
.btn.pri{background:#2f7fd0;color:#fff;border-color:transparent;font-weight:700}
.btn.stop{background:#c0272d;color:#fff;border-color:transparent;font-weight:700;width:100%;padding:14px;font-size:16px}
.btn:disabled{opacity:.4}
.tabs{display:flex;gap:6px}.tab{flex:1;padding:12px 0;text-align:center;border-radius:14px;
 border:1px solid #2c3a4f;background:#1d2635;color:#93a3ba;font-size:15px}
.tab.on{background:#2f7fd0;color:#fff;font-weight:700;border-color:transparent}
.step{display:flex;align-items:center;gap:10px;padding:10px 0;border-bottom:1px solid #2c3a4f}
.step:last-child{border-bottom:none}
.dot{width:26px;height:26px;border-radius:50%;border:2px solid #2c3a4f;display:flex;
 align-items:center;justify-content:center;font-size:12px;flex:0 0 26px}
.step.done .dot{background:#2f7fd0;color:#fff;border-color:transparent}
.grid{display:grid;grid-template-columns:1fr 1fr;gap:8px}
.metric{background:#141a24;border-radius:12px;padding:9px 11px}
.metric .v{font-size:18px;font-weight:700}
.param{display:flex;justify-content:space-between;align-items:center;padding:8px 0;border-bottom:1px solid #2c3a4f}
.param:last-child{border-bottom:none}
.param input{width:80px;padding:7px;border-radius:9px;border:1px solid #2c3a4f;
 background:#141a24;color:#e8edf5;text-align:right;font-size:14px}
.note{font-size:12px;color:#93a3ba;line-height:1.5}
canvas{width:100%;height:64px;display:block}
</style></head><body>
<div class="top"><span class="title">童车控制</span>
<span><span class="badge warn" id="modeBadge">CALIB</span>
<span class="badge off" id="connBadge">未连接</span></span></div>

<div class="page on" id="page-drive"><div class="drive">
 <div class="card thr"><div class="lab">油门</div>
  <div class="slider v" id="thrSlider"><div class="dead"></div>
   <div class="fill" id="thrFill"></div><div class="centerline"></div>
   <div class="thumb" id="thrThumb">0</div></div>
  <div class="lab">前 / 后 · 松手回零</div></div>
 <div class="main">
  <div class="card"><div class="lab">电位器读数</div><div class="big" id="potVal">-</div>
   <div class="note">归一化位置 <span id="normVal">-</span>% · 转向输出 <span id="spwmVal">-</span>%</div></div>
  <div class="card"><div class="lab">转向（拖动滑块，松手回中）</div>
   <div class="slider h" id="steerSlider"><div class="dead"></div>
    <div class="fill" id="fill"></div><div class="centerline"></div>
    <div class="act" id="actMark"></div><div class="thumb" id="thumb">0</div></div>
   <div class="row" style="justify-content:space-between"><span class="lab">左</span>
    <span class="lab">误差 <b id="errVal">0</b></span><span class="lab">右</span></div>
   <div class="note">蓝滑块=目标，橙点=电位器实际，灰区=死区</div></div>
  <button class="btn pri" id="modeBtn">进入 NORMAL</button>
 </div></div>
 <button class="btn stop" id="estop">急停</button>
</div>

<div class="page" id="page-cal">
 <div class="card"><div class="lab">当前电位器读数（实时）</div>
  <div class="big" id="calPot">-</div>
  <div class="note">当前生效标定 左 <span id="curL">-</span> · 中 <span id="curC">-</span> · 右 <span id="curR">-</span></div></div>
 <div class="card" id="steps"></div>
 <div class="row"><button class="btn" id="calReset" style="flex:1">重来</button>
 <button class="btn pri" id="calSave" style="flex:2" disabled>保存标定到 Flash</button></div>
 <p class="note" id="calMsg"></p>
 <p class="note">进入标定页自动切 CALIB 断输出。顺序：车轮摆直记中位，
 再手动打满左、打满右。保存前固件会校验顺序、行程和是否顶格。</p>
</div>

<div class="page" id="page-debug">
 <div class="grid" id="metrics"></div>
 <div class="card" style="margin-top:10px"><div class="lab">转向误差曲线</div>
  <canvas id="chart" width="640" height="128"></canvas></div>
 <div class="card"><div class="lab">参数（改完自动保存到 Flash）</div>
  <div class="param"><span>kp</span><input id="p_kp" type="number" step="0.05"></div>
  <div class="param"><span>kd</span><input id="p_kd" type="number" step="0.01"></div>
  <div class="param"><span>死区 %</span><input id="p_deadband" type="number" step="0.5"></div>
  <div class="param"><span>转向输出上限 %</span><input id="p_smax" type="number"></div>
  <div class="param"><span>驱动输出上限 %</span><input id="p_dmax" type="number"></div>
  <div class="param"><span>转向最小输出 %</span><input id="p_smin" type="number"></div>
  <div class="param"><span>转向方向（1 正 / -1 反）</span><input id="p_steerDir" type="number" step="2" min="-1" max="1"></div>
  <div class="param"><span>失联看门狗 ms</span><input id="p_watchdog" type="number" step="50"></div>
 </div>
 <div class="row"><button class="btn jog" data-s="-30" style="flex:1">转向左点动</button>
 <button class="btn jog" data-s="30" style="flex:1">转向右点动</button>
 <button class="btn jog" data-t="15" style="flex:1">驱动点动</button></div>
 <p class="note">点动需在 NORMAL 模式，按住有效、松开停。</p>
</div>

<div class="tabs"><div class="tab on" data-tab="drive">控制</div>
<div class="tab" data-tab="cal">标定</div><div class="tab" data-tab="debug">调试</div></div>

<script>
const $=id=>document.getElementById(id);
let ws=null,thr=0,steer=0,mode=0,paramsLoaded=false;
function connect(){ws=new WebSocket('ws://'+location.hostname+':81/');
 ws.onopen=()=>{$('connBadge').textContent='已连接';$('connBadge').className='badge'};
 ws.onclose=()=>{$('connBadge').textContent='断开重连中';$('connBadge').className='badge off';
  setTimeout(connect,1000)};
 ws.onmessage=e=>render(JSON.parse(e.data));}
connect();
function send(o){if(ws&&ws.readyState===1)ws.send(JSON.stringify(o))}
setInterval(()=>send({type:'cmd',thr:thr,steer:steer}),50);

document.querySelectorAll('.tab').forEach(t=>t.onclick=()=>{
 document.querySelectorAll('.tab').forEach(x=>x.classList.toggle('on',x===t));
 document.querySelectorAll('.page').forEach(p=>p.classList.toggle('on',p.id==='page-'+t.dataset.tab));
 if(t.dataset.tab==='cal')send({type:'mode',mode:0});});

function bindSlider(el,axis,range,cb){let drag=false;
 const set=e=>{const r=el.getBoundingClientRect();
  const p=axis==='h'?(e.clientX-r.left)/r.width:(e.clientY-r.top)/r.height;
  cb(Math.max(-range,Math.min(range,Math.round((axis==='h'?p*2-1:1-p*2)*range))))};
 el.addEventListener('pointerdown',e=>{drag=true;el.setPointerCapture(e.pointerId);set(e)});
 el.addEventListener('pointermove',e=>{if(drag)set(e)});
 const rel=()=>{drag=false;cb(0)};
 el.addEventListener('pointerup',rel);el.addEventListener('pointercancel',rel);}
bindSlider($('steerSlider'),'h',100,v=>steer=v);
bindSlider($('thrSlider'),'v',100,v=>thr=v);

$('modeBtn').onclick=()=>send({type:'mode',mode:mode?0:1});
$('estop').onclick=()=>{thr=0;steer=0;send({type:'stop'})};
document.querySelectorAll('.jog').forEach(b=>{
 const on=e=>{e.preventDefault();if(b.dataset.s)steer=+b.dataset.s;if(b.dataset.t)thr=+b.dataset.t};
 const off=()=>{steer=0;thr=0};
 b.addEventListener('pointerdown',on);b.addEventListener('pointerup',off);
 b.addEventListener('pointerleave',off);});

const calSteps=[['C','中位','车轮摆直，点记录'],['L','左极限','手动打满左，点记录'],
 ['R','右极限','手动打满右，点记录']];
let cal={C:-1,L:-1,R:-1};
function renderSteps(){
 $('steps').innerHTML=calSteps.map(s=>
  `<div class="step ${cal[s[0]]>=0?'done':''}"><div class="dot">${cal[s[0]]>=0?'✓':''}</div>
   <div style="flex:1"><b>${s[1]}</b><div class="note">${s[2]}</div></div>
   <b>${cal[s[0]]>=0?cal[s[0]]:'—'}</b>
   <button class="btn pri" onclick="send({type:'calib',step:'${s[0]}'})">记录</button></div>`).join('');
 $('calSave').disabled=!(cal.C>=0&&cal.L>=0&&cal.R>=0);}
$('calReset').onclick=()=>{cal={C:-1,L:-1,R:-1};renderSteps()};
$('calSave').onclick=()=>send({type:'calib_save'});
renderSteps();

['kp','kd','deadband','smax','dmax','smin','watchdog','steerDir'].forEach(k=>{
 $('p_'+k).addEventListener('change',()=>{
  const o={type:'param'};
  ['kp','kd','deadband','smax','dmax','smin','watchdog','steerDir'].forEach(x=>o[x]=parseFloat($('p_'+x).value));
  send(o);});});

const hist=[];
function render(s){mode=s.mode;
 $('modeBadge').textContent=s.mode?'NORMAL':'CALIB';
 $('modeBadge').className='badge'+(s.mode?'':' warn');
 $('modeBtn').textContent=s.mode?'NORMAL 中（点按回 CALIB）':'进入 NORMAL';
 $('potVal').textContent=s.pot;$('calPot').textContent=s.pot;
 $('normVal').textContent=Math.round(s.norm);
 $('spwmVal').textContent=Math.round(s.spwm);
 $('errVal').textContent=Math.round(s.err);
 $('curL').textContent=s.potL;$('curC').textContent=s.potC;$('curR').textContent=s.potR;
 const tp=(steer+100)/2,ap=(s.norm+100)/2;
 $('thumb').style.left=tp+'%';$('thumb').textContent=steer;
 $('actMark').style.left=ap+'%';
 const f=$('fill');f.style.left=Math.min(50,tp)+'%';f.style.width=Math.abs(tp-50)+'%';
 const thp=50-thr/2;
 $('thrThumb').style.top=thp+'%';$('thrThumb').textContent=thr;
 const tf=$('thrFill');tf.style.top=Math.min(50,thp)+'%';tf.style.height=Math.abs(thp-50)+'%';
 if(s.calC!==cal.C||s.calL!==cal.L||s.calR!==cal.R){
  cal={C:s.calC,L:s.calL,R:s.calR};renderSteps();}
 $('calMsg').textContent=s.calMsg||'';
 if(!paramsLoaded){paramsLoaded=true;
  ['kp','kd','deadband','smax','dmax','smin','watchdog','steerDir'].forEach(k=>$('p_'+k).value=s[k]);}
 hist.push(s.err);if(hist.length>90)hist.shift();
 const c=$('chart'),x=c.getContext('2d');
 x.clearRect(0,0,640,128);x.strokeStyle='#4a90d9';x.lineWidth=3;x.beginPath();
 hist.forEach((v,i)=>{const px=i/89*640,py=64-v*0.55;i?x.lineTo(px,py):x.moveTo(px,py)});x.stroke();
 const m=[['电位器原始',s.potRaw],['电位器滤波',s.pot],['转向误差',Math.round(s.err)],
  ['转向 PWM',Math.round(s.spwm)+'%'],['驱动 PWM',Math.round(s.dpwm)+'%'],
  ['模式',s.mode?'NORMAL':'CALIB'],['循环频率',s.loopHz+' Hz'],
  ['距上次指令',s.lastCmdMs+' ms'],['故障',s.fault?'是':'否']];
 $('metrics').innerHTML=m.map(a=>`<div class="metric"><div class="lab">${a[0]}</div>
  <div class="v">${a[1]}</div></div>`).join('');}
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

    /* 从 Flash 读标定与参数 */
    prefs.begin("car", false);
    potL = prefs.getInt("L", DEF_POT_L);
    potC = prefs.getInt("C", DEF_POT_C);
    potR = prefs.getInt("R", DEF_POT_R);

    /* 参数版本号：pv!=2 时强制重置控制参数为新默认（保留 L/C/R 标定） */
    uint8_t pv = prefs.getUChar("pv", 0);
    if (pv != 2) {
        kp       = 0.9f;
        kd       = 0.06f;
        deadband = 1.5f;
        smax     = 65.0f;
        dmax     = 40.0f;
        smin     = 22.0f;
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
        prefs.putUChar("pv", 2);
    } else {
        kp         = prefs.getFloat("kp", 0.9f);
        kd         = prefs.getFloat("kd", 0.06f);
        deadband   = prefs.getFloat("db", 1.5f);
        smax       = prefs.getFloat("sm", 65.0f);
        dmax       = prefs.getFloat("dm", 40.0f);
        smin       = prefs.getFloat("si", 22.0f);
        watchdogMs = prefs.getUInt("wd", 400);
        steerDir   = prefs.getChar("sdir", -1);
        if (steerDir >= 0) steerDir = 1; else steerDir = -1;
    }

    /* WiFi AP */
    WiFi.softAP("CarBridge", "12345678");
    server.begin();

    /* HTTP 页面 */
    web.on("/", [](){ web.send_P(200, "text/html", HTML_PAGE); });
    web.begin();

    /* WebSocket */
    wsServer.begin();
    wsServer.onEvent(wsEvent);

    lastCmdMs = millis();
    hzWindowStart = millis();
}

/* ========== loop ========== */
void loop() {
    /* ===== TCP 接收 ===== */
    if (!client.connected()) {
        if (server.hasClient()) {
            client = server.accept();
            client.println("$BOOT esp32 v4 ready");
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

    /* ===== 失联看门狗 ===== */
    uint32_t now = millis();
    if (now - lastCmdMs > watchdogMs) {
        thrCmd  = 0;
        normTgt = 0;
        ctrlSrc = 0;
    }

    /* ===== 控制输出 ===== */
    float err = (float)normTgt - norm;

    if (fault) {
        digitalWrite(PIN_DRV_EN, LOW);
        digitalWrite(PIN_STR_EN, LOW);
        drive_pwm(0); steer_pwm(0);
        drvDuty = 0; steerOut = 0;
    } else if (mode == 0) {
        /* CALIB：不输出 */
        digitalWrite(PIN_DRV_EN, LOW);
        digitalWrite(PIN_STR_EN, LOW);
        drive_pwm(0); steer_pwm(0);
        drvDuty = 0; steerOut = 0;
    } else {
        digitalWrite(PIN_DRV_EN, HIGH);
        digitalWrite(PIN_STR_EN, HIGH);

        /* 驱动：thrCmd 已是 % 单位（web thr/100*dmax 或 TCP SET_DRV） */
        drvDuty = thrCmd;
        drive_pwm(drvDuty);

        /* 转向 PD 闭环（归一化 -100..100） */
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

            if (fabsf(err) < deadband) {
                steerOut = 0;
                stallSinceMs = 0;
                stallLocked = false;
            } else if (stallLocked &&
                       abs(normTgt - stallLockTgt) <= 2 &&
                       ((err > 0) == (stallLockTgt - norm > 0))) {
                /* 堵转锁定中且目标没明显变化：保持停转，不顶死 */
                steerOut = 0;
            } else {
                stallLocked = false;
                /* PD：P 管跟随，D 对实际速度刹车，防过冲 */
                float u = kp * err - kd * normVel;
                /* 静摩擦补偿：tanh 平滑加 smin，避免 0->smin 的硬跳变。
                   用 /3 不用 /6：/6 时误差约 6 以内输出不到 smin=22% 推不动 */
                u += smin * tanhf(err / 3.0f);
                if (u > smax)  u =  smax;
                if (u < -smax) u = -smax;
                steerOut = u;

                /* 堵转保护：输出不小但位置 700ms 几乎不动 -> 停转锁定 */
                if (fabsf(steerOut) > smin * 0.8f) {
                    if (stallSinceMs == 0) {
                        stallSinceMs = cnow;
                        stallNormRef = norm;
                    } else if (cnow - stallSinceMs > 700) {
                        if (fabsf(norm - stallNormRef) < 1.5f) {
                            stallLocked = true;
                            stallLockTgt = normTgt;
                            steerOut = 0;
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

    /* ===== WebSocket 状态推送（每 100ms） ===== */
    static uint32_t lastPush = 0;
    if (now - lastPush >= 100) {
        lastPush = now;
        pushStatus();
    }

    /* ===== TCP 周期遥测（500ms，保持兼容） ===== */
    static uint32_t lastTcp = 0;
    if (now - lastTcp >= 500 && client.connected()) {
        lastTcp = now;
        client.printf("$POT=%ld,NORM=%.1f,ERR=%.1f,MODE=%u,DPWM=%.1f,SPWM=%.1f,OK=%u\r\n",
            (long)pot, norm, err, mode, drvDuty, steerOut, fault ? 0 : 1);
    }

    wsServer.loop();
    web.handleClient();
    delay(1);
}
