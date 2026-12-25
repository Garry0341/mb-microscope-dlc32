#include "ScopePanel.h"
#include "Limit.h"
#include "Machine/MachineConfig.h"
#include "System.h"
#include "lvgl.h"

#include <Preferences.h>
#include <WiFi.h>
#include "ScopeMotion.h"
namespace WebUI {bool scopeJoin(const char*,const char*);}
#include <math.h>

extern "C" lv_font_t scope_font;

namespace {
enum Action : uint16_t {
    OpenSettings = 1, Back, ReleaseOrHold, ConfirmRelease, Estop, CancelPanel, AlarmDetail, ClearAlarm,
    JogXL, JogXR, JogYU, JogYD, JogZU, JogZD, HomeX, HomeY, HomeZ, EditZ, Lamp, LampLevel,
    SpeedTab, AxisTab, LinkTab, BeepToggle, EditStepXY, EditStepZ,
    DragXY, AcceptNumber, EraseNumber, NegateNumber, DecimalNumber,
    HomeAll, Points, Tools, Wireless, ChangeMode, SetName, SetPass, SaveWifi, Space, WifiDel, ShapeToggle,
    StepCycle, FocusCycle, MarkHere, Recall, CutTab, MotorsTab, Scan, MoreWifi,
    Key0 = 64, Field0 = 100, Zone0 = 130, Slot0=140, Wifi0=150, Char0=180
};
enum class Page { Main, Settings, Number, Release, Alarm, Points, Wifi, NetworkList };
constexpr uint8_t axesCount = 3;
constexpr uint16_t updateIntervalMs = 100;
constexpr int trackX=78,trackY=119,trackSize=105,carriageSize=16,trackInset=8,trackSpan=89;
lv_obj_t *xyValue, *xySize, *zSize, *keyText;
lv_style_t cutStyle;
struct Point {float x,y;bool saved;};
Point points[3]={};
int slot=0,keyboard=0,networkOffset=0;
bool password=false, scanning=false;
char ssid[33]={}, pass[64]={};
constexpr const char* keyPages[]={"1234567890qwertyuiopasdfghjkl-zxcvbnm_@.","1234567890QWERTYUIOPASDFGHJKL-ZXCVBNM_@.","!@#$%^&*()_+=-{}[]:;,./?<>|~\"'\\`"};
void pointsPage();
void wifiPage();
void networkList();
lv_obj_t *root, *statusLabel, *releaseLabel, *stopLabel, *bridge, *carriage, *zValue, *zSlide, *lampSlide, *lampValue, *lampLabel;
lv_obj_t *editText, *editMessage, *alarmRelease, *editZButton, *releaseButton;
lv_obj_t* jogButtons[6];
lv_obj_t* homeButtons[5];
lv_style_t background, paper, accent, buttonStyle, pressed, faded, danger, ink, heading, numeric, subdued, railStyle;
lv_style_t sliderTrack, sliderFill, sliderKnob, houseInk;
Page page = Page::Main;
uint8_t tab = 0;
uint8_t reportedAlarm = 0;
bool ignoreEstopClick = false;
bool pendingLockAfterReset = false;
uint8_t pendingHomeMask = 0; // bit0=X, bit1=Y, bit2=Z, 0xFF=All
bool lampDragging = false;
bool xyPressed = false, xyDragging = false;
lv_point_t xyStart, xyCenter;
float draftX, draftY;
bool replaceInput = true;
uint32_t nextUpdate = 0;
bool beepEnabled = true;

uint16_t editField = 0;
char input[16] = {};
uint32_t hintUntil;
Preferences storage;
float xyStep = 1.0f, zStep = 0.01f;
int lampPercent = 100;
constexpr const char* rateLabels[]={"默认速度","加速度","减速度","速度上限","加速上限","减速上限","点按速度"};
constexpr const char* rateUnits[]={"mm/s","mm/s²","mm/s²","mm/s","mm/s²","mm/s²","mm/s"};
constexpr const char* cutNames[]={"左下宽","左下高","右下宽","右下高"};
void event(lv_obj_t* obj, lv_event_t signal);
void mainPage();
void settingsPage(uint8_t selected);

void beep() {
    if (beepEnabled) scopeBeep();
}

void fillStyle(lv_style_t& style, uint32_t color, uint32_t border, int radius, int padding = 0) {
    lv_style_copy(&style, &lv_style_plain);
    style.body.main_color = style.body.grad_color = lv_color_hex(color);
    style.body.border.color = lv_color_hex(border);
    style.body.border.width = border == color ? 0 : 1;
    style.body.border.opa = LV_OPA_COVER;
    style.body.radius = radius;
    style.body.padding.left = style.body.padding.right = padding;
    style.body.padding.top = style.body.padding.bottom = padding;
}

void textStyle(lv_style_t& style, uint32_t color, lv_font_t* font) {
    lv_style_copy(&style, &lv_style_plain);
    style.text.color = lv_color_hex(color);
    style.text.font = font;
}

void place(lv_obj_t* obj, int x, int y, int width, int height) {
    lv_obj_set_size(obj, width, height);
    lv_obj_set_pos(obj, x, y);
}

lv_obj_t* box(int x, int y, int width, int height, lv_style_t* style) {
    auto obj = lv_obj_create(root, nullptr);
    place(obj, x, y, width, height);
    lv_obj_set_style(obj, style);
    lv_obj_set_click(obj, false);
    return obj;
}

lv_obj_t* label(lv_obj_t* parent, const char* text, lv_style_t* style = &ink) {
    auto obj = lv_label_create(parent, nullptr);
    lv_label_set_style(obj, LV_LABEL_STYLE_MAIN, style);
    lv_label_set_text(obj, text);
    return obj;
}

lv_obj_t* at(int x, int y, const char* text, lv_style_t* style = &ink) {
    auto obj = label(root, text, style);
    lv_obj_set_pos(obj, x, y);
    return obj;
}

void setText(lv_obj_t* obj, const char* text) {
    if (strcmp(lv_label_get_text(obj), text) != 0) lv_label_set_text(obj, text);
}

lv_obj_t* button(int x, int y, int width, int height, const char* text, uint16_t action, bool red = false) {
    auto obj = lv_btn_create(root, nullptr);
    place(obj, x, y, width, height);
    lv_btn_set_style(obj, LV_BTN_STYLE_REL, red ? &danger : &buttonStyle);
    lv_btn_set_style(obj, LV_BTN_STYLE_PR, red ? &danger : &pressed);
    lv_btn_set_style(obj, LV_BTN_STYLE_INA, &faded);
    lv_obj_set_user_data(obj, reinterpret_cast<void*>(action));
    lv_obj_set_event_cb(obj, event);
    label(obj, text, red ? &subdued : &ink);
    return obj;
}

lv_obj_t* homeButton(int x, int y, int width, int height, const char* axis, uint16_t action) {
    auto obj = button(x, y, width, height, axis, action);
    lv_btn_set_layout(obj, LV_LAYOUT_OFF);
    auto letter = lv_obj_get_child(obj, nullptr);
    lv_obj_set_pos(letter, (width - 29) / 2, (height - lv_obj_get_height(letter)) / 2);
    static const lv_point_t outline[] = {
        {0, 6}, {7, 0}, {14, 6}, {12, 6}, {12, 14}, {9, 14}, {9, 10},
        {5, 10}, {5, 14}, {2, 14}, {2, 6}, {0, 6},
    };
    auto icon = lv_line_create(obj, nullptr);
    lv_line_set_points(icon, outline, sizeof(outline) / sizeof(outline[0]));
    lv_line_set_style(icon, LV_LINE_STYLE_MAIN, &houseInk);
    lv_obj_set_pos(icon, (width - 29) / 2 + 15, (height - 15) / 2);
    lv_obj_set_click(icon, false);
    return obj;
}

lv_obj_t* slider(int x, int y, int width, int height, int max, uint16_t action = 0) {
    auto obj = lv_slider_create(root, nullptr);
    place(obj, x, y, width, height);
    lv_slider_set_style(obj, LV_SLIDER_STYLE_BG, &sliderTrack);
    lv_slider_set_style(obj, LV_SLIDER_STYLE_INDIC, &sliderFill);
    lv_slider_set_style(obj, LV_SLIDER_STYLE_KNOB, &sliderKnob);
    lv_slider_set_knob_in(obj, true);
    lv_slider_set_range(obj, 0, max);
    lv_obj_set_click(obj, action != 0);
    if (action) {
        lv_obj_set_user_data(obj, reinterpret_cast<void*>(action));
        lv_obj_set_event_cb(obj, event);
    }
    return obj;
}

void enabled(lv_obj_t* obj, bool value) {
    if (!obj) return;
    const auto state = lv_btn_get_state(obj);
    if (!value && state != LV_BTN_STATE_INA) lv_btn_set_state(obj, LV_BTN_STATE_INA);
    if (value && state == LV_BTN_STATE_INA) lv_btn_set_state(obj, LV_BTN_STATE_REL);
}

void start(Page value) {
    lampDragging = false;
    xyPressed = xyDragging = false;
    page = value;
    hintUntil=0;
    lv_obj_clean(root);
    lv_obj_set_style(root, &background);
}

void header(const char* title,bool controls){
    at(10,16,title,&heading);
    statusLabel=at(112,16,"");
    if(controls){
        releaseButton=button(239,5,100,43,"锁定电机",ReleaseOrHold);
        releaseLabel=lv_obj_get_child(releaseButton,nullptr);
    } else button(256,5,83,43,"返回",Back);
    stopLabel=lv_obj_get_child(button(346,4,128,46,"急停",Estop,true),nullptr);
}
void mainPage(){
    start(Page::Main);
    header("标本观察",true);
    box(6,55,253,208,&paper);
    xyValue=at(16,64,"X --   Y --");
    auto pad=box(trackX,trackY,trackSize,trackSize,&background);
    lv_obj_set_click(pad,true);
    lv_obj_set_protect(pad,LV_PROTECT_PRESS_LOST);
    lv_obj_set_user_data(pad,reinterpret_cast<void*>(DragXY));
    lv_obj_set_event_cb(pad,event);
    auto z=Scope::zones;
    const float w=Axes::_axis[0]->_maxTravel,h=Axes::_axis[1]->_maxTravel;
    if(z.enabled() && z.valid(w,h)){
        int l=ceilf(z.left/w*trackSpan),r=ceilf(z.right/w*trackSpan);
        int lh=ceilf(z.lh/h*trackSpan),rh=ceilf(z.rh/h*trackSpan);
        box(trackX+8,trackY+97-lh,l,lh,&cutStyle);
        box(trackX+97-r,trackY+97-rh,r,rh,&cutStyle);
    }
    bridge=box(trackX+8,150,trackSpan,1,&railStyle);
    carriage=box(121,140,16,16,&accent);
    jogButtons[0]=button(74,83,113,34,"↑",JogYU);
    jogButtons[1]=button(74,225,113,34,"↓",JogYD);
    jogButtons[2]=button(12,125,49,63,"←",JogXL);
    jogButtons[3]=button(201,125,50,63,"→",JogXR);
    xySize=lv_obj_get_child(button(10,209,61,48,"",StepCycle),nullptr);
    box(265,55,209,126,&paper);
    at(276,65,"对焦");
    zSize=lv_obj_get_child(button(345,60,120,33,"",FocusCycle),nullptr);
    jogButtons[4]=button(272,99,44,48,"↑",JogZU);
    editZButton=button(320,99,99,48,"",EditZ);
    zValue=lv_obj_get_child(editZButton,nullptr);
    jogButtons[5]=button(423,99,44,48,"↓",JogZD);
    zSlide=slider(277,154,185,17,1000);
    box(265,186,209,77,&paper);
    at(276,194,"照明");
    lampLabel=lv_obj_get_child(button(383,189,83,32,"",Lamp),nullptr);
    lampSlide=slider(276,225,134,32,100,LampLevel);
    lampValue=at(417,231,"100%");
    button(6,269,116,45,"标记点",Points);
    button(128,269,117,45,"左上归零",HomeAll);
    button(251,269,108,45,"配网",Wireless);
    button(365,269,109,45,"设置",OpenSettings);
    nextUpdate=millis();
}
float configuredRate(int row,int axis){return Scope::rates[axis].v[row];}
Scope::Zones draftZones={};
float zoneValue(int i){
    auto z=draftZones;
    float v[]={z.left,z.lh,z.right,z.rh};
    return v[i];
}
void settingsPage(uint8_t selected){
    start(Page::Settings);tab=selected;header("设置",false);
    const uint16_t actions[]={SpeedTab,MotorsTab,CutTab,AxisTab,LinkTab};
    const char* tabs[]={"移动","上限","避让","归零","设备"};
    for(int i=0;i<5;i++){
        auto b=button(7+94*i,56,89,36,tabs[i],actions[i]);
        if(tab==i)lv_btn_set_style(b,LV_BTN_STYLE_REL,&pressed);
    }
    box(7,98,466,216,&paper);
    char value[64];
    if(tab<=1){
        for(int i=0;i<3;i++){snprintf(value,sizeof(value),"%c",'X'+i);at(213+i*96,103,value);}
        const int rows[]={0,1,2,6,3,4,5};
        for(int j=0;j<(tab?3:4);j++){
            int r=rows[tab*4+j],y=128+45*j;
            at(16,y+9,rateLabels[r]);at(91,y+9,rateUnits[r]);
            for(int i=0;i<3;i++){
                snprintf(value,sizeof(value),"%.6g",configuredRate(r,i));
                button(174+i*98,y,91,39,value,Field0+3*r+i);
            }
        }
        if(tab)at(19,275,"上限按轴保存，修改后请先低速测试");
    }else if(tab==2){
        at(18,110,"底部避让区    mm");
        for(int i=0;i<4;i++){
            at(20+i/2*229,161+i%2*60,cutNames[i]);
            snprintf(value,sizeof(value),"%.2f",zoneValue(i));
            button(105+i/2*229,151+i%2*60,116,43,value,Zone0+i);
        }
        at(18,275,!Scope::geometryReady()?"请检查限位配置":Scope::zones.disabled()?"已就绪    避让区未启用(全0)":"已配置    Y 向上    X 向左");
    }else if(tab==3){
        at(18,111,"左上归零    先 Y 后 X");
        for(int i=0;i<3;i++){
            int y=146+i*54;
            at(20,y+9,i==0?"X   向左   0":i==1?"Y   向上   MAX":"Z   对焦");
            at(211,y+9,scopeHomeAvailable(i)?"已配置":"未配置");
            homeButton(348,y,103,43,i==0?"X":i==1?"Y":"Z",HomeX+i);
        }
    }else{
        at(18,112,"触摸提示音");button(334,104,122,38,beepEnabled?"开启":"关闭",BeepToggle);
        at(18,162,"输入整形");button(334,153,122,38,Scope::shapingEnabled()?"已开启":Scope::calibrated()?"启用":"未标定",ShapeToggle);
        at(18,208,"自动扫频与标定    请连接电脑 USB");
        at(18,249,"主板地址");
        String ip=(WiFi.status()==WL_CONNECTED?WiFi.localIP():WiFi.softAPIP()).toString();
        at(193,249,ip.c_str());
        at(18,282,"串口    115200 bps");
    }
    nextUpdate=millis();
}
void pointsPage(){
    start(Page::Points);header("标记点",false);
    char t[60];
    for(int i=0;i<3;i++){
        if(points[i].saved)snprintf(t,sizeof(t),"%c   %.2f / %.2f",'A'+i,points[i].x,points[i].y);
        else snprintf(t,sizeof(t),"%c    空",'A'+i);
        auto b=button(10,57+49*i,460,43,t,Slot0+i);
        if(i==slot)lv_btn_set_style(b,LV_BTN_STYLE_REL,&pressed);
    }
    at(15,214,"仅移动 XY，保持当前焦距");
    button(10,250,225,56,"标记当前视野",MarkHere);
    button(243,250,227,56,"返回标记点",Recall);
}
void wifiPage(){
    start(Page::Wifi);header("无线网络",false);
    button(7,55,108,35,"扫描",Scan);
    button(120,55,112,35,"名称",SetName);
    button(237,55,112,35,"密码",SetPass);
    button(354,55,119,35,"保存",SaveWifi);
    keyText=at(12,96,"");
    auto keys=keyPages[keyboard];
    for(size_t i=0;keys[i];i++){
        char k[]={keys[i],0};
        button(7+47*(i%10),122+38*(i/10),44,35,k,Char0+i);
    }
    button(7,276,124,39,"abc / #",ChangeMode);
    button(138,276,147,39,"空格",Space);
    button(292,276,179,39,"退格",WifiDel);
}
void networkList(){
    start(Page::NetworkList);header("选择网络",false);
    int n=WiFi.scanComplete();
    if(n<0)at(16,87,scanning?"扫描中":"扫描失败，请输入名称");
    else for(int i=0;i<4&&networkOffset+i<n;i++){
        auto name=WiFi.SSID(networkOffset+i);
        button(10,56+50*i,459,44,name.c_str(),Wifi0+i);
    }
    button(10,265,220,45,"输入名称",SetName);
    button(241,265,228,45,"下一页",MoreWifi);
}
void refreshNumber() { setText(editText, input[0] ? input : "—"); }

void numberPage(uint16_t action, const char* title, float current, const char* unit) {
    start(Page::Number);
    header(title, false);
    editField = action;
    replaceInput = true;
    snprintf(input, sizeof(input), "%.7g", current);
    box(44, 55, 392, 52, &paper);
    editText = at(59, 69, "", &numeric);
    at(336, 72, unit);
    refreshNumber();
    constexpr uint16_t keys[] = {Key0 + 7, Key0 + 8, Key0 + 9, EraseNumber, Key0 + 4, Key0 + 5, Key0 + 6, NegateNumber,
                                 Key0 + 1, Key0 + 2, Key0 + 3, DecimalNumber, Key0, CancelPanel, AcceptNumber};
    constexpr const char* titles[] = {"7", "8", "9", "退格", "4", "5", "6", "±", "1", "2", "3", ".", "0", "取消", "确定"};
    for (int i = 0; i < 15; ++i) button(44 + (i % 4) * 99, 114 + (i / 4) * 43, i == 14 ? 194 : 95, 37, titles[i], keys[i]);
    editMessage = at(44, 288, "");
}

float coordinate(int axis) {
    steps_t steps[MAX_N_AXIS];
    float position[MAX_N_AXIS];
    get_steps(steps);
    steps_to_mpos(position, steps);
    return position[axis];
}

float normalized(axis_t axis, float position) {
    const float min = axis==Z_AXIS?limitsMinPosition(axis):0;
    const float travel = axis==Z_AXIS?limitsMaxPosition(axis)-min:Axes::_axis[axis]->_maxTravel;
    if (travel <= 0 || !(scopeHomedAxes() & (1 << axis))) return 0.5f;
    return fminf(1, fmaxf(0, (position - min) / travel));
}

bool canJog() {
    return sys.state() == State::Idle && !scopeReleased() && !scopeAlarm();
}

bool zHomed() {
    return (scopeHomedAxes() & (1U << Z_AXIS)) != 0;
}

void hint(const char* text) {
    setText(statusLabel, text);
    hintUntil = millis() + 1900;
}

bool canPosition(unsigned axes, const char* unhomed) {
    if ((scopeHomedAxes() & axes) != axes) {
        hint(unhomed);
        return false;
    }
    if (!canJog()) {
        if (scopeReleased()) hint("请先锁定电机");
        else if (sys.state() != State::Idle && !scopeAlarm()) hint("运动中");
        return false;
    }
    return true;
}

void drawCarriage(float x, float y) {
    const int centerX = trackX + trackInset + lroundf(trackSpan * x);
    const int centerY = trackY + trackInset + lroundf(trackSpan * (1.0f - y));
    lv_obj_set_y(bridge, centerY - 2);
    lv_obj_set_pos(carriage, centerX - carriageSize / 2, centerY - carriageSize / 2);
}

void drawActualCarriage() {
    drawCarriage(normalized(X_AXIS, coordinate(X_AXIS)), normalized(Y_AXIS, coordinate(Y_AXIS)));
}

float axisTarget(axis_t axis, float fraction) {
    return Axes::_axis[axis]->_maxTravel*fraction;
}

void alarmPage() {
    start(Page::Alarm);
    header("报警", false);
    char code[16];
    const auto alarm = scopeAlarm();
    snprintf(code, sizeof(code), "ALARM:%u", alarm);
    box(12, 48, 456, 257, &paper);
    at(25, 62, code, &numeric);
    at(25, 100, alarm == 1 ? "触发硬限位" : alarm == 2 ? "超出行程" : alarm == 9 ? "回零未找到限位" : alarm == 13 ? "已急停" : "运动报警", &heading);
    at(25, 140, "检查限位、接线和运动路径。");
    at(25, 172, "排除故障后解除报警，再按需归零。");
    button(246, 248, 98, 38, "关闭详情", CancelPanel);
    alarmRelease = button(351, 248, 102, 38, alarm == 13 ? "解除急停" : "解除报警", ClearAlarm);
    enabled(alarmRelease, true);
}

void releasePage() {
    start(Page::Release);
    header("电机释放", false);
    box(12, 49, 456, 248, &paper);
    at(25, 75, "释放后电机失去保持力。", &heading);
    at(25, 123, "先支撑 Z 轴，锁定后需要重新归零。");
    button(243, 230, 98, 40, "取消", CancelPanel);
    button(352, 230, 102, 40, "释放", ConfirmRelease);
}

bool send(const char* command, float acceleration = 0) {
    if (scopeQueue(command, acceleration)) return true;
    hint("指令队列已满");
    return false;
}

void jog(int axis, bool positive) {
    if (!canJog()) return;
    const auto homed = scopeHomedAxes();
    if (axis < 2 && (homed & 3) != 3) { hint("XY未归零"); return; }
    if (axis == 2 && (homed & 4) == 0) { hint("Z未归零"); return; }
    const float step = axis == Z_AXIS ? zStep : xyStep;
    const float feed = Scope::defaultFeed(1U<<axis,true);
    char command[64];
    snprintf(command, sizeof(command), "$J=G21G91%c%.3fF%.3f", 'X' + axis, positive ? step : -step, feed);
    send(command);
}

void goZ(float value) {
    if (!canPosition(4, "Z未归零")) return;
    char command[64];
    const float feed = Scope::defaultFeed(4,false);
    snprintf(command, sizeof(command), "$J=G21G90G53Z%.3fF%.3f", value, feed);
    send(command);
}

void dragXY(lv_event_t signal) {
    if (signal == LV_EVENT_PRESSED || signal == LV_EVENT_PRESSING) {
        lv_point_t point;
        lv_indev_get_point(lv_indev_get_act(), &point);
        if (signal == LV_EVENT_PRESSED) {
            xyCenter = { static_cast<lv_coord_t>(lv_obj_get_x(carriage) + carriageSize / 2),
                         static_cast<lv_coord_t>(lv_obj_get_y(carriage) + carriageSize / 2) };
            xyStart = point;
            xyPressed = abs(point.x - xyCenter.x) <= 28 && abs(point.y - xyCenter.y) <= 28;
            return;
        }
        if (!xyPressed) return;
        const int dx = point.x - xyStart.x;
        const int dy = point.y - xyStart.y;
        if (!xyDragging && abs(dx) < 7 && abs(dy) < 7) return;
        if (!xyDragging) beep();
        xyDragging = true;
        draftX = fminf(1, fmaxf(0, (xyCenter.x + dx - trackX - trackInset) / static_cast<float>(trackSpan)));
        draftY = fminf(1, fmaxf(0, 1.0f - (xyCenter.y + dy - trackY - trackInset) / static_cast<float>(trackSpan)));
        drawCarriage(draftX, draftY);
    } else if (signal == LV_EVENT_RELEASED || signal == LV_EVENT_PRESS_LOST) {
        if (signal == LV_EVENT_RELEASED && xyDragging && canPosition(3, "XY未归零")) {
            const auto xFeed = Scope::defaultFeed(1,false);
            const auto yFeed = Scope::defaultFeed(2,false);
            char command[84];
            snprintf(command, sizeof(command), "$J=G21G90G53X%.3fY%.3fF%.3f",
                     axisTarget(X_AXIS, draftX), axisTarget(Y_AXIS, draftY), fminf(xFeed, yFeed));
            send(command);
        }
        xyPressed = xyDragging = false;
        drawActualCarriage();
    }
}

void lampSet(int percent) {
    if (!scopeLampBound()) {
        hint("照明未配置");
        return;
    }
    if (scopeStopped()) return;
    if (percent < 0) percent = 0;
    if (percent > 100) percent = 100;
    scopeSetLamp(percent);
}

void applyNumber() {
    char* end;
    const float value = strtof(input, &end);
    const bool allowZero = (editField == EditZ) || (editField >= Zone0 && editField < Zone0 + 4);
    if (end == input || *end || !isfinite(value) || (!allowZero && value <= 0) || (editField >= Zone0 && editField < Zone0 + 4 && value < 0)) {
        setText(editMessage, "请输入有效数值");
        return;
    }
    if (editField == EditZ) {
        if (value < limitsMinPosition(Z_AXIS) || value > limitsMaxPosition(Z_AXIS)) {
            setText(editMessage, "超出 Z 轴行程");
            return;
        }
        goZ(value);
        mainPage();
        return;
    }
    if (editField == EditStepXY || editField == EditStepZ) {
        if (editField == EditStepXY) { xyStep = value; storage.putFloat("stepXY", value); }
        else { zStep = value / 1000.0f; storage.putFloat("stepZ", zStep); }
    } else if (editField >= Field0 && editField < Field0 + 21) {
        const int row = (editField - Field0) / 3;
        const int axis = (editField - Field0) % 3;
        auto r=Scope::rates[axis];
        r.v[row]=value;
        if(!r.valid(Axes::_axis[axis]->_stepsPerMm)){
            setText(editMessage,"检查速度上限、加减速上限与步频");return;
        }
        char cmd[125];
        auto v=r.v;
        snprintf(cmd,sizeof(cmd),"$SM=%c,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g",'X'+axis,v[0],v[1],v[2],v[3],v[4],v[5],v[6]);
        if(!send(cmd))return;
    }else if(editField>=Zone0 && editField<Zone0+4){
        auto z=draftZones;
        float* ptr[]={&z.left,&z.lh,&z.right,&z.rh};
        *ptr[editField-Zone0]=value;
        if(z.left+z.right>=Axes::_axis[0]->_maxTravel||fmaxf(z.lh,z.rh)>=Axes::_axis[1]->_maxTravel){
            setText(editMessage,"超出行程");return;
        }
        draftZones=z;
        if(z.valid(Axes::_axis[0]->_maxTravel,Axes::_axis[1]->_maxTravel)){
            char cmd[84];snprintf(cmd,sizeof(cmd),"$SM=CUT,%.6g,%.6g,%.6g,%.6g",z.left,z.lh,z.right,z.rh);
            if(!send(cmd))return;
        }
    }
    if(editField==EditStepXY||editField==EditStepZ)mainPage();else settingsPage(tab);
}

void startHomeAction(uint8_t mask) {
    // 0xFF 表示全部归零（先 Y 后 X 再 Z），否则为单轴 bitmask
    if (mask == 0xFF) {
        if (!Scope::geometryReady()) { hint("检查避让限位"); return; }
    } else {
        for (int i = 0; i < 3; ++i) {
            if ((mask & (1U << i)) && !scopeHomeAvailable(i)) { hint("限位未配置"); return; }
        }
    }
    if (scopeStopped() || scopeAlarm()) {
        // 急停或报警态（含软限位报警）下点归零：先退出急停/清报警，再自动上锁并归零
        pendingHomeMask = mask;
        pendingLockAfterReset = true;
        scopeClearStop();
        if (page == Page::Alarm) mainPage();
        return;
    }
    if (scopeReleased()) {
        // 释放态下点归零：自动先上锁电机，待上锁完成后自动触发归零
        pendingHomeMask = mask;
        send("$ME");
        return;
    }
    if (state_is(State::Idle) || state_is(State::Alarm)) {
        if (mask == 0xFF) send("$H");
        else if (mask == 1) send("$HX");
        else if (mask == 2) send("$HY");
        else if (mask == 4) send("$HZ");
    }
}

void event(lv_obj_t* obj, lv_event_t signal) {
    const uint16_t action = reinterpret_cast<uintptr_t>(lv_obj_get_user_data(obj));
    if (action == DragXY) {
        dragXY(signal);
        return;
    }
    if (action == LampLevel) {
        if (signal == LV_EVENT_PRESSED) {
            lampDragging = true;
            beep();
        }
        if (signal == LV_EVENT_VALUE_CHANGED) {
            char text[8];
            snprintf(text, sizeof(text), "%d%%", lv_slider_get_value(obj));
            setText(lampValue, text);
        }
        if (signal == LV_EVENT_PRESS_LOST) lampDragging = false;
        if (signal == LV_EVENT_RELEASED) {
            lampDragging = false;
            lampPercent = lv_slider_get_value(obj);
            if (scopeLampPercent() > 0) lampSet(lampPercent);
        }
        return;
    }
    if (action == Estop) {
        if (signal == LV_EVENT_PRESSED && !scopeStopped()) {
            // 按下瞬间零延迟急停，并忽略本次松手产生的 CLICKED，避免一松手误解除
            ignoreEstopClick = true;
            pendingLockAfterReset = false;
            pendingHomeMask = 0;
            scopeStop();
            beep();
            return;
        }
        if (signal == LV_EVENT_PRESS_LOST) {
            ignoreEstopClick = false;
            return;
        }
        if (signal == LV_EVENT_CLICKED) {
            if (ignoreEstopClick) {
                ignoreEstopClick = false;
                return;
            }
            if (scopeStopped()) {
                // 急停态下再次点击右上角大按钮直接解除急停
                beep();
                scopeClearStop();
                if (page == Page::Alarm) mainPage();
            }
        }
        return;
    }
    if (signal != LV_EVENT_CLICKED) return;
    beep();
    if (action >= Key0 && action <= Key0 + 9) {
        if (replaceInput) { input[0] = '\0'; replaceInput = false; }
        const size_t length = strlen(input);
        if (length < sizeof(input) - 2) { input[length] = '0' + action - Key0; input[length + 1] = '\0'; }
        refreshNumber();
        return;
    }
    if (action >= Field0 && action < Field0 + 21) {
        const int row = (action - Field0) / 3, axis = (action - Field0) % 3;
        char title[36];
        snprintf(title, sizeof(title), "%c %s", 'X' + axis, rateLabels[row]);
        numberPage(action, title, configuredRate(row, axis), rateUnits[row]);
        return;
    }
    if(action>=Zone0 && action<Zone0+4){numberPage(action,cutNames[action-Zone0],zoneValue(action-Zone0),"mm");return;}
    if(action>=Slot0 && action<Slot0+3){slot=action-Slot0;pointsPage();return;}
    if(action>=Wifi0 && action<Wifi0+4){
        auto name=WiFi.SSID(networkOffset+action-Wifi0);
        strlcpy(ssid,name.c_str(),sizeof(ssid));WiFi.scanDelete();
        password=true;wifiPage();return;
    }
    if(action>=Char0||action==Space||action==WifiDel){
        auto dest=password?pass:ssid;
        int len=strlen(dest);
        if(action==WifiDel){
            if(len){do{--len;}while(len && (dest[len]&0xc0)==0x80);dest[len]=0;}
        }else if(len<(password?63:32)){
            dest[len]=action==Space?' ':keyPages[keyboard][action-Char0];dest[len+1]=0;
        }
        return;
    }
    switch (action) {
        case Scan:
            if(!state_is(State::Idle)&&!state_is(State::Alarm)){hint("运动中");break;}
            networkOffset=0;
            WiFi.scanDelete();
            scanning=WiFi.scanNetworks(true)==WIFI_SCAN_RUNNING;
            networkList(); break;
        case MoreWifi: networkOffset+=4;if(networkOffset>=WiFi.scanComplete())networkOffset=0;networkList();break;
        case SetName: password=false;wifiPage();break;
        case SetPass: password=true;wifiPage();break;
        case ChangeMode: keyboard=(keyboard+1)%3;wifiPage();break;
        case SaveWifi:
            if(WebUI::scopeJoin(ssid,pass)){
                memset(pass,0,sizeof(pass));mainPage();hint("已保存请重启");
            }else hint("检查名称密码");
            break;
        case Wireless: password=false;keyboard=0;memset(pass,0,sizeof(pass));wifiPage();break;
        case ShapeToggle:
            if(Scope::calibrated())send(Scope::shapingEnabled()?"$IS=OFF":"$IS=ON");
            else hint("请先标定");
            break;
        case Points: pointsPage();break;
        case MarkHere:
            if(canPosition(3,"XY未归零")){
                points[slot]={coordinate(0),coordinate(1),true};pointsPage();
            }
            break;
        case Recall:
            if(points[slot].saved && canPosition(3,"XY未归零")){
                char cmd[88];snprintf(cmd,sizeof(cmd),"$J=G21G90G53X%.3fY%.3fF%.3f",points[slot].x,points[slot].y,Scope::defaultFeed(3,false));
                if(send(cmd))mainPage();
            }else if(!points[slot].saved)hint("请先标记");
            break;
        case HomeAll:
            startHomeAction(0xFF);
            break;
        case StepCycle:
            if(sys.state()==State::Idle||sys.state()==State::Alarm){tab=0;numberPage(EditStepXY,"视野步距",xyStep,"mm");}
            break;
        case FocusCycle:tab=0;numberPage(EditStepZ,"对焦步距",zStep*1000,"µm");break;
        case MotorsTab:settingsPage(1);break;
        case CutTab:draftZones=Scope::zones;settingsPage(2);break;
        case OpenSettings: settingsPage(0); break;
        case Back:
        case CancelPanel: if (page == Page::Number && editField >= Field0) settingsPage(tab); else {memset(pass,0,sizeof(pass));mainPage();} break;
        case SpeedTab: settingsPage(0); break;
        case AxisTab: settingsPage(3); break;
        case LinkTab: settingsPage(4); break;
        case ReleaseOrHold:
            pendingHomeMask = 0;
            if (scopeStopped()) {
                // 急停态下点「锁定电机」：先退出急停，待软复位完毕后自动锁定电机
                pendingLockAfterReset = true;
                scopeClearStop();
            } else if (scopeReleased()) {
                send("$ME");
            } else {
                // 取消二次确认弹窗，点一下直接释放/解锁电机
                send("$MD");
            }
            break;
        case ConfirmRelease: if (send("$MD")) mainPage(); break;
        case AlarmDetail: alarmPage(); break;
        case ClearAlarm:
            if (scopeStopped()) {
                scopeClearStop();
                mainPage();
            } else if (send("$X")) mainPage();
            break;
        case JogXL: jog(0, false); break;
        case JogXR: jog(0, true); break;
        case JogYU: jog(1, true); break;
        case JogYD: jog(1, false); break;
        case JogZU: jog(2, true); break;
        case JogZD: jog(2, false); break;
        case HomeX:
        case HomeY:
        case HomeZ: {
            const int axis = action - HomeX;
            startHomeAction(static_cast<uint8_t>(1U << axis));
            break;
        }
        case EditZ:
            if (canPosition(4, "Z未归零")) numberPage(EditZ, "输入 Z 坐标", coordinate(2), "mm");
            break;
        case Lamp: lampSet(scopeLampPercent() > 0 ? 0 : (lampPercent ? lampPercent : 100)); break;
        case BeepToggle: beepEnabled = !beepEnabled; storage.putBool("beep", beepEnabled); settingsPage(tab); break;
        case EditStepXY: numberPage(action, "XY 点动步距", xyStep, "mm"); break;
        case EditStepZ: numberPage(action, "Z 点动步距", zStep * 1000, "µm"); break;
        case AcceptNumber: applyNumber(); break;
        case EraseNumber:
            if (replaceInput) { input[0] = '\0'; replaceInput = false; }
            else if (input[0]) input[strlen(input) - 1] = '\0';
            refreshNumber();
            break;
        case NegateNumber:
            if (editField != EditZ) break;
            replaceInput = false;
            if (input[0] == '-') memmove(input, input + 1, strlen(input));
            else if (strlen(input) < sizeof(input) - 2) { memmove(input + 1, input, strlen(input) + 1); input[0] = '-'; }
            refreshNumber();
            break;
        case DecimalNumber:
            if (replaceInput) { strcpy(input, "0"); replaceInput = false; }
            if (!strchr(input, '.') && strlen(input) < sizeof(input) - 2) strcat(input, ".");
            refreshNumber();
            break;
    }
}

void alertClicked(lv_obj_t* obj, lv_event_t signal) {
    if (signal == LV_EVENT_CLICKED && scopeAlarm()) { beep(); alarmPage(); }
}
}  // namespace

void scopePanelInit() {
    root = lv_scr_act();
    storage.begin("scope_panel", false);
    beepEnabled = storage.getBool("beep", true);
    xyStep=storage.getFloat("stepXY",xyStep);
    zStep=storage.getFloat("stepZ",zStep);
    fillStyle(cutStyle,0xffcfb2,0xd58259,1);
    fillStyle(background, 0xEFF5FA, 0xEFF5FA, 0);
    fillStyle(paper, 0xFFFFFF, 0xB6CDD3, 8);
    fillStyle(accent, 0x1769B0, 0x1769B0, 5);
    fillStyle(buttonStyle, 0xE4F1FC, 0xB4CDDE, 5);
    fillStyle(pressed, 0xA5D5FC, 0x21776E, 5);
    fillStyle(faded, 0xECF2F4, 0xB6CDD3, 5);
    fillStyle(danger, 0xB92834, 0xA82632, 5);
    fillStyle(railStyle, 0x79A1A6, 0x79A1A6, 2);
    fillStyle(sliderTrack, 0xD8E7E9, 0xABC8CC, 14);
    fillStyle(sliderFill, 0x4A9EEE, 0x4A9EEE, 14);
    fillStyle(sliderKnob, 0xFFFFFF, 0x1769B0, 14);
    sliderKnob.body.border.width = 2;
    lv_style_copy(&houseInk, &lv_style_plain);
    houseInk.line.color = lv_color_hex(0x153C44);
    houseInk.line.width = 2;
    textStyle(ink, 0x153C44, &scope_font);
    textStyle(heading, 0x152F3C, &scope_font);
    textStyle(numeric, 0x153C44, &lv_font_roboto_22);
    textStyle(subdued, 0xFFFFFF, &scope_font);
    mainPage();
}

void scopePanelUpdate() {
    const uint32_t now = millis();
    if (static_cast<int32_t>(now - nextUpdate) < 0) return;
    nextUpdate = now + updateIntervalMs;
    const auto alarm = scopeAlarm();
    static uint32_t displayedRevision;
    const auto revision = scopeRevision();
    static unsigned loaded;
    if (revision != displayedRevision || loaded!=Scope::revision) {
        loaded=Scope::revision;
        if(page==Page::Settings && tab==2)draftZones=Scope::zones;
        displayedRevision = revision;
        if (page == Page::Settings) settingsPage(tab);
    }
    if (alarm != reportedAlarm) {
        reportedAlarm = alarm;
        if (alarm) { alarmPage(); return; }
        if (!alarm && page == Page::Alarm) { mainPage(); return; }
    }
    char text[40];
    const auto error = scopeLastError();
    static uint32_t errorUntil;
    static uint8_t lastError;
    if (error) { lastError = error; errorUntil = now + 1800; }
    if (scopeStopped()) setText(statusLabel, "已急停");
    else if (alarm) { snprintf(text, sizeof(text), "ALARM:%u", alarm); setText(statusLabel, text); }
    else if (static_cast<int32_t>(hintUntil - now) > 0) {}
    else if (lastError && static_cast<int32_t>(errorUntil - now) > 0) {
        snprintf(text, sizeof(text), "指令错误 %u", lastError); setText(statusLabel, text);
    }     else if (Scope::sweeping) setText(statusLabel,"扫频中");
    else if (sys.state() == State::Homing) setText(statusLabel, "归零中");
    else if (scopeReleased()) setText(statusLabel, "电机已释放");
    else if (sys.state() == State::Alarm) setText(statusLabel, "未归零");
    else if (sys.state() != State::Idle) setText(statusLabel, "运动中");
    else if ((scopeHomedAxes() & 3) == 3) setText(statusLabel, "待机");
    else {
        const auto mask = scopeHomedAxes();
        snprintf(text, sizeof(text), "%s%s%s未归零", mask & 1 ? "" : "X", mask & 2 ? "" : "Y", mask & 4 ? "" : "Z");
        setText(statusLabel, text);
    }
    if (pendingLockAfterReset && !scopeStopped() && !scopeAlarm() && (sys.state() == State::Idle || sys.state() == State::Alarm)) {
        pendingLockAfterReset = false;
        if (scopeReleased()) {
            send("$ME");
        }
    }
    if (pendingHomeMask && !scopeStopped() && !scopeAlarm() && !scopeReleased() && (sys.state() == State::Idle || sys.state() == State::Alarm)) {
        const uint8_t mask = pendingHomeMask;
        pendingHomeMask = 0;
        if (mask == 0xFF) send("$H");
        else if (mask == 1) send("$HX");
        else if (mask == 2) send("$HY");
        else if (mask == 4) send("$HZ");
    }
    setText(stopLabel, scopeStopped() ? "解除急停" : "急停");
    lv_obj_set_click(statusLabel, alarm != 0);
    lv_obj_set_event_cb(statusLabel, alertClicked);
    if (page == Page::Alarm) { enabled(alarmRelease, true); return; }
    if(page==Page::NetworkList && scanning && WiFi.scanComplete()!=WIFI_SCAN_RUNNING){scanning=false;networkList();return;}
    if(page==Page::Wifi){
        char buf[88];
        if(password)snprintf(buf,sizeof(buf),"密码   %u / 63    ********",unsigned(strlen(pass)));
        else snprintf(buf,sizeof(buf),"名称   %s",ssid);
        setText(keyText,buf);
    }
    if (page != Page::Main) return;
    if((scopeHomedAxes()&3)==3)snprintf(text,sizeof(text),"X %.2f   Y %.2f mm",coordinate(0),coordinate(1));
    else snprintf(text,sizeof(text),"视野    XY 未归零");
    setText(xyValue,text);
    snprintf(text,sizeof(text),"%.3g\nmm",xyStep);setText(xySize,text);
    snprintf(text,sizeof(text),"步距 %.4g µm",zStep*1000);setText(zSize,text);

    setText(releaseLabel, scopeReleased() ? "锁定电机" : "电机释放");
    enabled(releaseButton, sys.state() == State::Idle || sys.state() == State::Alarm || scopeStopped());
    const bool allowJog = canJog();
    // 相对移动必须先归零才能操作（X/Y 需双轴归零，Z 需 Z 轴归零）
    const auto homed = scopeHomedAxes();
    for(int i=0;i<6;i++) enabled(jogButtons[i], allowJog && (i>=4 ? ((homed & 4) != 0) : (Scope::geometryReady() && (homed & 3) == 3)));
    enabled(editZButton, allowJog && zHomed());
    const float posZ = coordinate(2);
    if (zHomed()) { snprintf(text, sizeof(text), "%.3f mm", posZ); setText(zValue, text); }
    else setText(zValue, "--.--- mm");
    if (!xyPressed) drawActualCarriage();
    lv_slider_set_value(zSlide, normalized(Z_AXIS, posZ) * 1000, LV_ANIM_OFF);
    if (!lampDragging) {
        const int currentLamp = scopeLampPercent();
        if (currentLamp > 0) lampPercent = currentLamp;
        lv_slider_set_value(lampSlide, lampPercent, LV_ANIM_OFF);
        snprintf(text, sizeof(text), "%d%%", lampPercent);
        setText(lampValue, text);
    }
    setText(lampLabel, !scopeLampBound() ? "未配置" : scopeLampPercent() > 0 ? "开启" : "关闭");
}
