/**
 * ESP32 直控固件 v3：上位机协议 + 内置 Web 控制页面（手机 PWA）
 * TCP:23  电脑上位机
 * HTTP:80 手机浏览器访问 http://192.168.4.1 → 左右双滑块控制页
 */
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <esp_adc_cal.h>

/* ========== 引脚定义 ========== */
#define PIN_POT     34
#define PIN_DRV_P1  25
#define PIN_DRV_P2  26
#define PIN_STR_P1  27
#define PIN_STR_P2  14
#define PIN_DRV_EN  12
#define PIN_STR_EN  13

/* ========== 标定值 ========== */
static int32_t POT_L = 2613;
static int32_t POT_C = 3521;
static int32_t POT_R = 4095;

#define DRIVE_MAX   40.0f
#define DEADBAND    100     /* 误差<100 ADC 值不输出，更宽容 */

/* ========== 状态 ========== */
static uint8_t  mode     = 0;       /* 0=CALIB, 1=NORMAL */
static int32_t  steer_tgt = 3521;
static float    drv_duty  = 0;
static float    drv_tgt    = 0;
static float    kp         = 0.9f;
static float    smax       = 40.0f;
static uint8_t  fault      = 0;
static float    steer_out  = 0;
static volatile uint16_t pot = 3521;   /* 全局，供 web 路由读取 */

/* ========== TCP ========== */
static WiFiServer server(23);
static WiFiClient client;

static char rx_line[80];
static uint8_t rx_idx;

/* ========== Web 服务器（手机控制页） ========== */
static WebServer web(80);

static const char HTML_PAGE[] PROGMEM = R"HTML(
<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<meta name="apple-mobile-web-app-capable" content="yes">
<title>童车控制</title>
<style>
*{margin:0;padding:0;box-sizing:border-box;-webkit-tap-highlight-color:transparent}
body{font-family:sans-serif;background:#111;color:#eee;height:100vh;display:flex;flex-direction:column;overflow:hidden}
#top{padding:8px;background:#222;font-size:12px;display:flex;justify-content:space-between}
#body{flex:1;display:flex}
.col{flex:1;display:flex;flex-direction:column;align-items:center;justify-content:center;border:1px solid #333}
.col h3{margin:8px 0;color:#8af}
input[type=range]{-webkit-appearance:none;writing-mode:vertical-lr;width:60px;height:220px;background:#333;direction:rtl}
input[type=range]::-webkit-slider-thumb{-webkit-appearance:none;width:54px;height:34px;background:#0af;border-radius:6px}
.val{font-size:20px;margin-top:10px}
#estop{position:fixed;bottom:6px;left:50%;transform:translateX(-50%);
background:#c00;color:#fff;border:none;font-size:22px;padding:10px 40px;border-radius:20px}
#mode{position:fixed;top:38px;right:6px;background:#090;color:#fff;border:none;padding:6px 12px;border-radius:8px}
</style></head><body>
<div id="top"><span id="pot">POT:-</span><span id="err">ERR:-</span><span id="ok">OK</span></div>
<button id="mode" onclick="mode()">进入NORMAL</button>
<div id="body">
 <div class="col"><h3>驱动</h3>
  <input type="range" id="drv" min="-40" max="40" step="1" value="0">
  <div class="val" id="drvv">0%</div></div>
 <div class="col"><h3>转向</h3>
  <input type="range" id="tgt" min="2613" max="4095" step="1" value="3521">
  <div class="val" id="tgtv">3521</div></div>
</div>
<button id="estop" onclick="estop()">急停</button>
<script>
function send(u){fetch(u).catch(()=>{})}
const drv=document.getElementById('drv'), tgt=document.getElementById('tgt');
const drvv=document.getElementById('drvv'), tgtv=document.getElementById('tgtv');
const DRV_C=0, TGT_C=3521;
let normal=false;
let anim=null;

/* 松手回中动画 */
function springBack(el, mid, cb) {
 if(anim) cancelAnimationFrame(anim);
 const start=parseFloat(el.value), diff=mid-start, t0=performance.now();
 function step(t){
   const p=Math.min((t-t0)/300,1);          /* 300ms 弹回 */
   const v=start+diff*(1-Math.pow(1-p,3));  /* 缓出 */
   el.value=v; cb(v);
   if(p<1) anim=requestAnimationFrame(step);
 }
 anim=requestAnimationFrame(step);
}
drv.oninput=()=>{drvv.textContent=drv.value+'%';send('/drv?v='+drv.value)};
tgt.oninput=()=>{tgtv.textContent=tgt.value;send('/tgt?v='+tgt.value)};
drv.addEventListener('touchend',()=>springBack(drv,DRV_C,v=>{drvv.textContent=Math.round(v)+'%';send('/drv?v='+v)}));
tgt.addEventListener('touchend',()=>springBack(tgt,TGT_C,v=>{tgtv.textContent=Math.round(v);send('/tgt?v='+v)}));
drv.addEventListener('mouseup', ()=>springBack(drv,DRV_C,v=>{drvv.textContent=Math.round(v)+'%';send('/drv?v='+v)}));
tgt.addEventListener('mouseup', ()=>springBack(tgt,TGT_C,v=>{tgtv.textContent=Math.round(v);send('/tgt?v='+v)}));
function estop(){normal=false;drv.value=DRV_C;tgt.value=TGT_C;drvv.textContent='0%';tgtv.textContent='3521';document.getElementById('mode').textContent='进入NORMAL';document.getElementById('mode').style.background='#090';send('/stop')}
document.getElementById('mode').onclick=function(){
 normal=!normal;
 this.textContent=normal?'NORMAL中':'进入NORMAL';
 this.style.background=normal?'#c60':'#090';
 send('/mode?m='+(normal?1:0));
};
setInterval(()=>{fetch('/state').then(r=>r.json()).then(j=>{
 document.getElementById('pot').textContent='POT:'+j.pot;
 document.getElementById('err').textContent='ERR:'+j.err;
 document.getElementById('ok').textContent=j.ok?'OK':'FAULT';
 document.getElementById('ok').style.color=j.ok?'#0f0':'#f00';
}).catch(()=>{})},400);
</script></body></html>
)HTML";

/* web 路由处理 */
static void web_handle_root() { web.send(200, "text/html", HTML_PAGE); }
static void web_handle_state() {
    int32_t err = steer_tgt - (int32_t)pot;
    String json = "{\"pot\":" + String(pot) +
                  ",\"err\":" + String(err) +
                  ",\"ok\":" + String(fault ? 0 : 1) + "}";
    web.send(200, "application/json", json);
}
static void web_handle_drv() {
    if (web.hasArg("v")) drv_tgt = web.arg("v").toFloat();
    web_handle_state();
}
static void web_handle_tgt() {
    if (web.hasArg("v")) steer_tgt = web.arg("v").toInt();
    web_handle_state();
}
static void web_handle_stop() {
    mode = 0; drv_tgt = 0; steer_tgt = POT_C;
    web_handle_state();
}
static void web_handle_mode() {
    if (web.hasArg("m")) mode = web.arg("m").toInt() ? 1 : 0;
    web_handle_state();
}

/* ========== PWM 输出 ========== */
static void drive_pwm(float duty) {
    if (duty > DRIVE_MAX) duty = DRIVE_MAX;
    if (duty < -DRIVE_MAX) duty = -DRIVE_MAX;
    uint32_t cmp = (uint32_t)((duty > 0 ? duty : -duty) / 100.0f * 1023.0f);
    if (duty >= 0) { ledcWrite(PIN_DRV_P1, cmp); ledcWrite(PIN_DRV_P2, 0); }
    else { ledcWrite(PIN_DRV_P1, 0); ledcWrite(PIN_DRV_P2, cmp); }
}

static void steer_pwm(float duty) {
    if (duty > smax) duty = smax;
    if (duty < -smax) duty = -smax;
    uint32_t cmp = (uint32_t)((duty > 0 ? duty : -duty) / 100.0f * 1023.0f);
    if (duty >= 0) { ledcWrite(PIN_STR_P1, cmp); ledcWrite(PIN_STR_P2, 0); }
    else { ledcWrite(PIN_STR_P1, 0); ledcWrite(PIN_STR_P2, cmp); }
}

/* ========== 解析指令 ========== */
static void parse_cmd(void) {
    /* PING */
    if (strcmp(rx_line, "PING") == 0) {
        client.println("$PONG");
        return;
    }

    /* STOP */
    if (strcmp(rx_line, "STOP") == 0) {
        mode = 0;
        drv_tgt = 0;
        steer_tgt = POT_C;
        client.println("$PONG");
        return;
    }

    /* MODE NORMAL / CALIB */
    if (strncmp(rx_line, "MODE ", 5) == 0) {
        if (strcmp(rx_line + 5, "NORMAL") == 0) {
            mode = 1;
        } else if (strcmp(rx_line + 5, "CALIB") == 0) {
            mode = 0;
        }
        client.println("$PONG");
        return;
    }

    /* SET_TGT <val> */
    if (strncmp(rx_line, "SET_TGT ", 8) == 0) {
        steer_tgt = atoi(rx_line + 8);
        return;
    }

    /* SET_DRV <val> */
    if (strncmp(rx_line, "SET_DRV ", 8) == 0) {
        drv_tgt = atof(rx_line + 8);
        return;
    }

    /* POT_L/C/R <val> */
    if (strncmp(rx_line, "POT_L ", 6) == 0) {
        POT_L = atoi(rx_line + 6);
        return;
    }
    if (strncmp(rx_line, "POT_C ", 6) == 0) {
        POT_C = atoi(rx_line + 6);
        steer_tgt = POT_C;
        return;
    }
    if (strncmp(rx_line, "POT_R ", 6) == 0) {
        POT_R = atoi(rx_line + 6);
        return;
    }
}

void setup() {
    /* PWM 初始化：10kHz，10 位分辨率（0~1023） */
    ledcAttach(PIN_DRV_P1, 10000, 10);
    ledcAttach(PIN_DRV_P2, 10000, 10);
    ledcAttach(PIN_STR_P1, 10000, 10);
    ledcAttach(PIN_STR_P2, 10000, 10);

    /* EN 引脚 */
    pinMode(PIN_DRV_EN, OUTPUT);
    pinMode(PIN_STR_EN, OUTPUT);
    digitalWrite(PIN_DRV_EN, LOW);
    digitalWrite(PIN_STR_EN, LOW);

    /* ADC */
    analogReadResolution(12);

    /* WiFi AP */
    WiFi.softAP("CarBridge", "12345678");
    server.begin();

    /* Web 服务器 */
    web.on("/", web_handle_root);
    web.on("/state", web_handle_state);
    web.on("/drv", web_handle_drv);
    web.on("/tgt", web_handle_tgt);
    web.on("/stop", web_handle_stop);
    web.on("/mode", web_handle_mode);
    web.begin();

    steer_tgt = POT_C;
}

void loop() {
    /* ===== TCP 接收 ===== */
    if (!client.connected()) {
        if (server.hasClient()) {
            client = server.accept();
            client.println("$BOOT esp32 v2 ready");
        }
    } else {
        while (client.available()) {
            char c = client.read();
            if (c == '\n' || c == '\r') {
                if (rx_idx > 0) {
                    rx_line[rx_idx] = 0;
                    parse_cmd();
                    rx_idx = 0;
                }
            } else if (rx_idx < sizeof(rx_line) - 1) {
                rx_line[rx_idx++] = c;
            }
        }
    }

    /* ===== ADC 读取：16 次平均 + 4 次滑动窗口 ===== */
    static uint32_t pot_hist[4] = {0,0,0,0};
    static uint8_t  pot_idx = 0;
    uint32_t sum = 0;
    for (int i = 0; i < 16; i++) sum += analogRead(PIN_POT);
    pot_hist[pot_idx] = sum / 16;
    pot_idx = (pot_idx + 1) & 3;
    uint32_t wsum = 0;
    for (int i = 0; i < 4; i++) wsum += pot_hist[i];
    pot = wsum / 4;

    /* 故障检测（放宽到 ADC 满量程） */
    fault = (pot < 10 || pot > 4090) ? 1 : 0;

    /* ===== 控制逻辑 ===== */
    int32_t err = steer_tgt - (int32_t)pot;

    if (fault) {
        digitalWrite(PIN_DRV_EN, LOW);
        digitalWrite(PIN_STR_EN, LOW);
        drive_pwm(0); steer_pwm(0);
        drv_duty = 0; drv_tgt = 0;
        steer_out = 0;
    } else if (mode == 0) {
        /* CALIB 模式：只采样不输出 */
        digitalWrite(PIN_DRV_EN, LOW);
        digitalWrite(PIN_STR_EN, LOW);
        drive_pwm(0); steer_pwm(0);
        drv_duty = 0;
        steer_out = 0;
    } else {
        /* NORMAL 模式：EN 拉高 */
        digitalWrite(PIN_DRV_EN, HIGH);
        digitalWrite(PIN_STR_EN, HIGH);

        /* 驱动：直接跟随 drv_tgt */
        drv_duty = drv_tgt;
        drive_pwm(drv_duty);

        /* 转向 P 闭环 */
        steer_out = kp * (float)err;
        if (steer_out > smax) steer_out = smax;
        if (steer_out < -smax) steer_out = -smax;
        if (abs(err) < DEADBAND) steer_out = 0;
        steer_pwm(steer_out);
    }

    /* ===== 周期遥测（每 500ms） ===== */
    static uint32_t last_tx = 0;
    if (millis() - last_tx > 500) {
        last_tx = millis();
        if (client.connected()) {
            client.printf("$POT=%d,TGT=%d,ERR=%d,MODE=%d,DPWM=%.1f,SPWM=%.1f,OK=%d\r\n",
                          pot, steer_tgt, err, mode, drv_duty, steer_out, fault ? 0 : 1);
        }
    }

    delay(2);
    web.handleClient();
}
