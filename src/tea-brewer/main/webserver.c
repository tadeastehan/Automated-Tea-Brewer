/**
 * @file webserver.c
 * @brief Web server dashboard for Tea Brewer
 */

#include "webserver.h"
#include "web_icons.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_system.h"
#include "mdns.h"
#include "settings.h"
#include "uart_comm.h"
#include "cJSON.h"
#include <string.h>
#include <stdlib.h>

static const char *TAG = "webserver";

static httpd_handle_t server = NULL;

/* Forward declarations from ui_events - avoid including LVGL headers */
typedef enum {
    WEB_BREW_STATE_IDLE = 0,
    WEB_BREW_STATE_BREWING,
    WEB_BREW_STATE_INFUSING,
    WEB_BREW_STATE_TEABAG_DROPOFF,
    WEB_BREW_STATE_SCHEDULED
} web_brew_state_t;

extern uint8_t current_tea_index;
extern web_brew_state_t ui_get_brew_state(void);
extern uint8_t ui_get_brew_progress(void);
extern void ui_start_schedule_brew(uint8_t hour, uint8_t minute, uint8_t target_temp);
extern void ui_cancel_schedule_brew(void);
extern void brewNow(void *e);
extern void stopBrewing(void *e);
extern void wifi_config_reset(void);

/* Tea colors (hex values) — names live in settings so a preset rename sticks. */
static const char* tea_colors_hex[MAX_TEA_TYPES] = {
    "#92A202",  // Green Tea
    "#CE9958",  // Black Tea
    "#E7C789",  // Herbal Tea
    "#D76C6C",  // Fruit Tea
    "#C4BCB5",  // White Tea
    "#E9D257"   // Functional Tea
};

/* External from ui_events.c */
extern uint8_t current_tea_index;

/* Dashboard HTML - embedded directly */
static const char DASHBOARD_HTML[] = 
"<!DOCTYPE html>\n"
"<html lang=\"en\">\n"
"<head>\n"
"<meta charset=\"UTF-8\">\n"
"<meta name=\"viewport\" content=\"width=device-width, initial-scale=1, viewport-fit=cover\">\n"
"<meta name=\"theme-color\" content=\"#f6f0e6\">\n"
"<meta name=\"color-scheme\" content=\"light\">\n"
"<meta name=\"apple-mobile-web-app-capable\" content=\"yes\">\n"
"<meta name=\"mobile-web-app-capable\" content=\"yes\">\n"
"<meta name=\"apple-mobile-web-app-status-bar-style\" content=\"default\">\n"
"<meta name=\"apple-mobile-web-app-title\" content=\"Tea Brewer\">\n"
"<link rel=\"manifest\" href=\"/manifest.webmanifest\">\n"
"<link rel=\"apple-touch-icon\" href=\"/icon-192.png\">\n"
"<link rel=\"icon\" href=\"/icon-192.png\" type=\"image/png\">\n"
"<title>Automated Tea Brewer</title>\n"
"<style>\n"
"*{box-sizing:border-box;margin:0;padding:0}\n"
"html{-webkit-text-size-adjust:100%}\n"
"body{min-height:100vh;min-height:100dvh;background:#e7dcc8;color:#2c241c;font-family:system-ui,-apple-system,\"Segoe UI\",sans-serif;line-height:1.4}\n"
"button,input,select{font:inherit;color:inherit}\n"
"button{cursor:pointer}\n"
".app{width:min(430px,100%);margin:0 auto;height:100vh;height:100dvh;display:flex;flex-direction:column;background:#f6f0e6;position:relative}\n"
".top{padding:calc(14px + env(safe-area-inset-top)) 20px 6px;text-align:center}\n"
".brand{font-family:Georgia,\"Iowan Old Style\",\"Palatino Linotype\",Palatino,\"Noto Serif\",\"Liberation Serif\",serif;font-size:1.28rem;font-weight:600;letter-spacing:-0.02em;color:#3a2e24}\n"
".panel{flex:1;overflow:auto;padding:8px 16px 18px;-webkit-overflow-scrolling:touch}\n"
".view{display:none}\n"
".view.active{display:block}\n"
".lede{color:#5c5146;font-size:0.92rem;margin:4px 2px 12px}\n"
".hero{text-align:center;padding:8px 4px 4px}\n"
".state{display:inline-block;padding:5px 12px;border-radius:999px;background:var(--tea,#efe6d8);color:#2c241c;font-size:0.78rem;font-weight:700;letter-spacing:0.08em;text-transform:uppercase}\n"
".now{margin-top:10px;font-size:1.15rem;font-weight:600;color:#3a2e24}\n"
".temp{margin-top:4px;font-family:Georgia,\"Iowan Old Style\",Palatino,\"Noto Serif\",\"Liberation Serif\",serif;font-size:5rem;font-weight:600;letter-spacing:-0.045em;line-height:0.9;color:#3a2e24;font-variant-numeric:tabular-nums}\n"
".temp.is-empty{font-size:4rem;color:#b3a89c}\n"
".temp-unit{font-size:0.32em;font-weight:600;letter-spacing:0;margin-left:0.1em;color:#6e6256;vertical-align:0.78em}\n"
".hint,.caption,.motor{color:#5c5146;font-size:0.88rem}\n"
".hint{margin-top:8px}\n"
".progress{margin:14px 8px 0}\n"
".progress-bar{height:10px;background:#efe6d8;border-radius:999px;overflow:hidden}\n"
".progress-fill{height:100%;width:0;background:#5a4a3a;border-radius:999px;transition:width 0.45s ease}\n"
".progress .caption{margin-top:6px}\n"
".card{background:#fffdf9;border:1px solid rgba(90,74,58,0.12);border-radius:16px;padding:14px 14px 12px;margin-top:14px}\n"
".card h2{font-size:0.95rem;font-weight:650;color:#3a2e24;margin-bottom:10px}\n"
"#temp-graph{width:100%;height:112px;display:block}\n"
".btn{display:block;width:100%;margin-top:12px;padding:14px 16px;border-radius:14px;border:2px solid transparent;font-weight:650;font-size:1rem}\n"
".btn-brew{background:#5a4a3a;color:#fffdf9}\n"
".btn-stop{background:#9d342c;color:#fff}\n"
".btn-secondary{background:transparent;color:#5a4a3a;border-color:#cfc1b0}\n"
".btn-danger{background:transparent;color:#9d342c;border-color:#e7cbc7}\n"
".row{display:flex;align-items:center;justify-content:space-between;gap:12px;background:#f3eadb;border-radius:12px;padding:10px 12px;margin-bottom:8px}\n"
".row label{color:#3a2e24;font-size:0.92rem}\n"
".row input,.row select,.field input,.field select{border:1px solid #e0d5c6;background:#fffdf9;border-radius:10px;padding:10px 12px;font-size:16px;font-weight:600;font-variant-numeric:tabular-nums}\n"
".clock{display:flex;align-items:center;gap:6px}\n"
".clock input{width:58px;text-align:center}\n"
".clock span{font-weight:700;color:#5a4a3a}\n"
".field{display:flex;flex-direction:column;gap:6px;margin-bottom:10px}\n"
".field>input,.field>select{width:100%}\n"
".field span{font-size:0.82rem;color:#5c5146}\n"
".preset{background:#fffdf9;border:1px solid rgba(90,74,58,0.12);border-radius:16px;margin-bottom:10px;overflow:hidden}\n"
".preset-row{width:100%;display:flex;align-items:center;gap:12px;padding:12px;background:transparent;border:0;text-align:left}\n"
".swatch{width:36px;height:36px;border-radius:12px;flex:none;border:1px solid rgba(44,36,28,0.16)}\n"
".preset-copy{flex:1;min-width:0}\n"
".preset-name{display:block;font-weight:650;color:#2c241c}\n"
".preset-meta{display:block;color:#5c5146;font-size:0.85rem;margin-top:2px}\n"
".chev{color:#8a7d70;font-size:1.2rem;line-height:1}\n"
".preset-edit{padding:0 12px 12px;display:none}\n"
".preset.open .preset-edit{display:block}\n"
".edit-grid{display:grid;grid-template-columns:1fr 1fr;gap:8px}\n"
".edit-grid .wide{grid-column:1 / -1}\n"
".note{color:#5c5146;font-size:0.9rem;margin-bottom:10px}\n"
".tabs{display:grid;grid-template-columns:repeat(3,1fr);gap:6px;padding:8px 12px calc(8px + env(safe-area-inset-bottom));background:#fffdf9;border-top:1px solid rgba(90,74,58,0.12)}\n"
".tab{display:flex;align-items:center;justify-content:center;min-height:48px;padding:10px 4px;border:0;border-radius:14px;background:transparent;color:#6e6256}\n"
".tab svg{width:24px;height:24px;display:block}\n"
".tab[aria-selected=\"true\"]{background:#5a4a3a;color:#fffdf9}\n"
".hidden{display:none !important}\n"
"body.is-demo .wifi-block{display:none}\n"
".toasts{position:absolute;left:16px;right:16px;bottom:calc(68px + env(safe-area-inset-bottom));display:flex;flex-direction:column;gap:8px;z-index:3;pointer-events:none}\n"
".toast{padding:12px 14px;border-radius:12px;color:#fff;font-weight:650;box-shadow:0 8px 24px rgba(44,36,28,0.16)}\n"
".toast-success{background:#1f7a4d}\n"
".toast-error{background:#9d342c}\n"
".toast-info{background:#1e4e78}\n"
".toast-warning{background:#7a4e0d}\n"
"button:focus-visible,input:focus-visible,select:focus-visible{outline:2px solid #5a4a3a;outline-offset:2px}\n"
"input[type=number]::-webkit-outer-spin-button,input[type=number]::-webkit-inner-spin-button{-webkit-appearance:none;margin:0}\n"
"input[type=number]{-moz-appearance:textfield;appearance:textfield}\n"
"</style>\n"
"</head>\n"
"<body>\n"
"<div class=\"app\">\n"
"<header class=\"top\"><p class=\"brand\">Automated Tea Brewer</p></header>\n"
"<main class=\"panel\">\n"
"<section id=\"view-presets\" class=\"view\" role=\"tabpanel\" aria-labelledby=\"tab-presets\">\n"
"<p class=\"lede\">Name each cup, then set how hot and how long.</p>\n"
"<div id=\"preset-list\"></div>\n"
"</section>\n"
"<section id=\"view-control\" class=\"view\" role=\"tabpanel\" aria-labelledby=\"tab-control\">\n"
"<div class=\"hero\">\n"
"<p class=\"state\" id=\"brew-state\">—</p>\n"
"<p class=\"now\" id=\"current-tea\">Waiting for the brewer</p>\n"
"<p class=\"temp is-empty\" id=\"temperature\"><span class=\"temp-num\">—</span></p>\n"
"<p class=\"hint\" id=\"temp-hint\">Waiting for a reading</p>\n"
"<div id=\"progress-container\" class=\"hidden progress\">\n"
"<div class=\"progress-bar\"><div class=\"progress-fill\" id=\"progress-bar\"></div></div>\n"
"<p class=\"caption\"><span id=\"progress-value\">0%</span> through this brew</p>\n"
"</div>\n"
"</div>\n"
"<section class=\"card\">\n"
"<h2>Temperature trend</h2>\n"
"<canvas id=\"temp-graph\" data-points=\"0\"></canvas>\n"
"<p class=\"caption\" id=\"graph-caption\">The line fills in while this page is open.</p>\n"
"</section>\n"
"<button class=\"btn btn-brew\" id=\"btn-brew\" type=\"button\">Start brewing</button>\n"
"<button class=\"btn btn-stop hidden\" id=\"btn-stop\" type=\"button\">Stop</button>\n"
"<section class=\"card\" id=\"schedule-card\">\n"
"<h2>Schedule</h2>\n"
"<div id=\"schedule-fields\">\n"
"<div class=\"row\"><label>Time</label><div class=\"clock\"><input id=\"sched-hour\" inputmode=\"numeric\" maxlength=\"2\" value=\"07\" aria-label=\"Hour\" autocomplete=\"off\"><span aria-hidden=\"true\">:</span><input id=\"sched-min\" inputmode=\"numeric\" maxlength=\"2\" value=\"00\" aria-label=\"Minute\" autocomplete=\"off\"></div></div>\n"
"<div class=\"row\"><label for=\"sched-temp\">Preheat °C</label><input id=\"sched-temp\" type=\"number\" min=\"25\" max=\"100\" value=\"60\"></div>\n"
"</div>\n"
"<p class=\"note hidden\" id=\"schedule-busy\">Set a schedule after this brew.</p>\n"
"<p class=\"note hidden\" id=\"schedule-info\">Scheduled for <strong id=\"schedule-time\">07:00</strong></p>\n"
"<button class=\"btn btn-secondary\" id=\"btn-schedule\" type=\"button\">Set schedule</button>\n"
"<button class=\"btn btn-secondary hidden\" id=\"btn-cancel-sched\" type=\"button\">Cancel schedule</button>\n"
"</section>\n"
"<p class=\"motor\" id=\"motor-line\">Connecting</p>\n"
"</section>\n"
"<section id=\"view-settings\" class=\"view\" role=\"tabpanel\" aria-labelledby=\"tab-settings\">\n"
"<p class=\"lede\">Rest position and the network. Not the everyday brew.</p>\n"
"<section class=\"card\">\n"
"<h2>Idle position</h2>\n"
"<p class=\"note\">Where the arm rests between cups.</p>\n"
"<div class=\"row\"><label for=\"idle-pos\">Position %</label><input id=\"idle-pos\" type=\"number\" min=\"0\" max=\"100\" value=\"0\"></div>\n"
"<button class=\"btn btn-secondary\" id=\"btn-save-idle\" type=\"button\">Save idle position</button>\n"
"<button class=\"btn btn-secondary\" id=\"btn-go-idle\" type=\"button\">Go to idle position</button>\n"
"</section>\n"
"<section class=\"card wifi-block\">\n"
"<h2>Wi-Fi</h2>\n"
"<p class=\"note\">Clears the saved network and opens setup again. The brewer restarts.</p>\n"
"<button class=\"btn btn-danger\" id=\"btn-reset-wifi\" type=\"button\">Reset WiFi</button>\n"
"</section>\n"
"</section>\n"
"</main>\n"
"<nav class=\"tabs\" role=\"tablist\" aria-label=\"Sections\">\n"
"<button class=\"tab\" id=\"tab-presets\" type=\"button\" role=\"tab\" aria-label=\"Presets\" aria-selected=\"false\" aria-controls=\"view-presets\">\n"
"<svg class=\"lucide lucide-layout-grid\" xmlns=\"http://www.w3.org/2000/svg\" width=\"24\" height=\"24\" viewBox=\"0 0 24 24\" fill=\"none\" stroke=\"currentColor\" stroke-width=\"2\" stroke-linecap=\"round\" stroke-linejoin=\"round\" aria-hidden=\"true\"><rect width=\"7\" height=\"7\" x=\"3\" y=\"3\" rx=\"1\"/><rect width=\"7\" height=\"7\" x=\"14\" y=\"3\" rx=\"1\"/><rect width=\"7\" height=\"7\" x=\"14\" y=\"14\" rx=\"1\"/><rect width=\"7\" height=\"7\" x=\"3\" y=\"14\" rx=\"1\"/></svg>\n"
"</button>\n"
"<button class=\"tab\" id=\"tab-control\" type=\"button\" role=\"tab\" aria-label=\"Control\" aria-selected=\"false\" aria-controls=\"view-control\">\n"
"<svg class=\"lucide lucide-activity\" xmlns=\"http://www.w3.org/2000/svg\" width=\"24\" height=\"24\" viewBox=\"0 0 24 24\" fill=\"none\" stroke=\"currentColor\" stroke-width=\"2\" stroke-linecap=\"round\" stroke-linejoin=\"round\" aria-hidden=\"true\"><path d=\"M22 12h-2.48a2 2 0 0 0-1.93 1.46l-2.35 8.36a.25.25 0 0 1-.48 0L9.24 2.18a.25.25 0 0 0-.48 0l-2.35 8.36A2 2 0 0 1 4.49 12H2\"/></svg>\n"
"</button>\n"
"<button class=\"tab\" id=\"tab-settings\" type=\"button\" role=\"tab\" aria-label=\"Settings\" aria-selected=\"false\" aria-controls=\"view-settings\">\n"
"<svg class=\"lucide lucide-settings\" xmlns=\"http://www.w3.org/2000/svg\" width=\"24\" height=\"24\" viewBox=\"0 0 24 24\" fill=\"none\" stroke=\"currentColor\" stroke-width=\"2\" stroke-linecap=\"round\" stroke-linejoin=\"round\" aria-hidden=\"true\"><path d=\"M9.671 4.136a2.34 2.34 0 0 1 4.659 0 2.34 2.34 0 0 0 3.319 1.915 2.34 2.34 0 0 1 2.33 4.033 2.34 2.34 0 0 0 0 3.831 2.34 2.34 0 0 1-2.33 4.033 2.34 2.34 0 0 0-3.319 1.915 2.34 2.34 0 0 1-4.659 0 2.34 2.34 0 0 0-3.32-1.915 2.34 2.34 0 0 1-2.33-4.033 2.34 2.34 0 0 0 0-3.831A2.34 2.34 0 0 1 6.35 6.051a2.34 2.34 0 0 0 3.319-1.915\"/><circle cx=\"12\" cy=\"12\" r=\"3\"/></svg>\n"
"</button>\n"
"</nav>\n"
"<div class=\"toasts\" id=\"toasts\"></div>\n"
"</div>\n"
"<script>\n"
"if(new URLSearchParams(location.search).get('demo')==='1'){document.body.classList.add('is-demo');}\n"
"const TABS=['presets','control','settings'];\n"
"const COLORS=['#92A202','#CE9958','#E7C789','#D76C6C','#C4BCB5','#E9D257'];\n"
"const presets=COLORS.map(function(color,i){\n"
"return {name:['Green Tea','Black Tea','Herbal Tea','Fruit Tea','White Tea','Functional Tea'][i],color:color,temperature:80,infusion_time:120};\n"
"});\n"
"let selectedTea=0;\n"
"let openEditor=-1;\n"
"let idleLoaded=false;\n"
"let sawStatus=false;\n"
"const history=[];\n"
"const GRAPH_MAX=60;\n"
"function pad2(n){const v=parseInt(n,10);if(isNaN(v))return '00';return String(Math.max(0,v)).padStart(2,'0');}\n"
"function bindPad(id,max){\n"
"const el=document.getElementById(id);\n"
"function apply(){let v=parseInt(el.value,10);if(isNaN(v))v=0;v=Math.min(max,Math.max(0,v));el.value=pad2(v);}\n"
"el.addEventListener('change',apply);\n"
"el.addEventListener('blur',apply);\n"
"}\n"
"function showToast(message,type){\n"
"const wrap=document.getElementById('toasts');\n"
"const el=document.createElement('div');\n"
"el.className='toast toast-'+(type||'info');\n"
"el.textContent=message;\n"
"wrap.appendChild(el);\n"
"setTimeout(function(){el.remove();},2800);\n"
"}\n"
"function showTab(name,updateHash){\n"
"if(TABS.indexOf(name)<0)name='presets';\n"
"TABS.forEach(function(id){\n"
"document.getElementById('view-'+id).classList.toggle('active',id===name);\n"
"document.getElementById('tab-'+id).setAttribute('aria-selected',id===name?'true':'false');\n"
"});\n"
"if(updateHash!==false&&location.hash!=='#'+name)history.replaceState(null,'','#'+name);\n"
"if(name==='control')requestAnimationFrame(drawGraph);\n"
"}\n"
"function formatState(s){\n"
"if(!s)return '—';\n"
"return s.split('_').map(function(w){return w.charAt(0).toUpperCase()+w.slice(1);}).join(' ');\n"
"}\n"
"function steepLabel(seconds){\n"
"const s=Math.max(0,parseInt(seconds,10)||0);\n"
"return pad2(Math.floor(s/60))+':'+pad2(s%60);\n"
"}\n"
"function tempChoices(current){\n"
"const values=[75,80,85,90,95,100];\n"
"if(values.indexOf(current)<0&&current>=75&&current<=100)values.push(current);\n"
"values.sort(function(a,b){return a-b;});\n"
"return values;\n"
"}\n"
"function renderPresets(){\n"
"const list=document.getElementById('preset-list');\n"
"list.textContent='';\n"
"presets.forEach(function(p,i){\n"
"const art=document.createElement('article');\n"
"art.className='preset'+(openEditor===i?' open':'');\n"
"art.id='preset-'+i;\n"
"const row=document.createElement('button');\n"
"row.type='button';\n"
"row.className='preset-row';\n"
"row.setAttribute('aria-expanded',openEditor===i?'true':'false');\n"
"const sw=document.createElement('span');\n"
"sw.className='swatch';\n"
"sw.style.background=p.color;\n"
"const copy=document.createElement('span');\n"
"copy.className='preset-copy';\n"
"const nm=document.createElement('span');\n"
"nm.className='preset-name';\n"
"nm.textContent=p.name;\n"
"const meta=document.createElement('span');\n"
"meta.className='preset-meta';\n"
"meta.textContent=p.temperature+'°C · '+steepLabel(p.infusion_time);\n"
"copy.appendChild(nm);\n"
"copy.appendChild(meta);\n"
"const chev=document.createElement('span');\n"
"chev.className='chev';\n"
"chev.setAttribute('aria-hidden','true');\n"
"chev.textContent=openEditor===i?'–':'+';\n"
"row.appendChild(sw);\n"
"row.appendChild(copy);\n"
"row.appendChild(chev);\n"
"row.addEventListener('click',function(){openEditor=openEditor===i?-1:i;selectedTea=i;renderPresets();});\n"
"const edit=document.createElement('div');\n"
"edit.className='preset-edit';\n"
"const nameField=document.createElement('label');\n"
"nameField.className='field wide';\n"
"const nameCap=document.createElement('span');\n"
"nameCap.textContent='Name';\n"
"const nameInput=document.createElement('input');\n"
"nameInput.className='name';\n"
"nameInput.maxLength=20;\n"
"nameInput.value=p.name;\n"
"nameInput.setAttribute('aria-label','Preset name');\n"
"nameField.appendChild(nameCap);\n"
"nameField.appendChild(nameInput);\n"
"const grid=document.createElement('div');\n"
"grid.className='edit-grid';\n"
"const tempField=document.createElement('label');\n"
"tempField.className='field';\n"
"const tempCap=document.createElement('span');\n"
"tempCap.textContent='Temperature';\n"
"const sel=document.createElement('select');\n"
"sel.className='temp';\n"
"tempChoices(p.temperature).forEach(function(v){\n"
"const opt=document.createElement('option');\n"
"opt.value=String(v);\n"
"opt.textContent=v+'°C';\n"
"if(v===p.temperature)opt.selected=true;\n"
"sel.appendChild(opt);\n"
"});\n"
"tempField.appendChild(tempCap);\n"
"tempField.appendChild(sel);\n"
"const timeField=document.createElement('label');\n"
"timeField.className='field';\n"
"const timeCap=document.createElement('span');\n"
"timeCap.textContent='Steep';\n"
"const clock=document.createElement('div');\n"
"clock.className='clock';\n"
"const mm=document.createElement('input');\n"
"mm.className='mm';\n"
"mm.inputMode='numeric';\n"
"mm.maxLength=2;\n"
"mm.value=pad2(Math.floor((p.infusion_time||0)/60));\n"
"mm.setAttribute('aria-label','Minutes');\n"
"const colon=document.createElement('span');\n"
"colon.textContent=':';\n"
"const ss=document.createElement('input');\n"
"ss.className='ss';\n"
"ss.inputMode='numeric';\n"
"ss.maxLength=2;\n"
"ss.value=pad2((p.infusion_time||0)%60);\n"
"ss.setAttribute('aria-label','Seconds');\n"
"clock.appendChild(mm);\n"
"clock.appendChild(colon);\n"
"clock.appendChild(ss);\n"
"timeField.appendChild(timeCap);\n"
"timeField.appendChild(clock);\n"
"grid.appendChild(tempField);\n"
"grid.appendChild(timeField);\n"
"const save=document.createElement('button');\n"
"save.type='button';\n"
"save.className='btn btn-brew';\n"
"save.textContent='Save preset';\n"
"save.addEventListener('click',function(){savePreset(i);});\n"
"const brew=document.createElement('button');\n"
"brew.type='button';\n"
"brew.className='btn btn-secondary';\n"
"brew.textContent='Brew this';\n"
"brew.addEventListener('click',function(){brewPreset(i);});\n"
"edit.appendChild(nameField);\n"
"edit.appendChild(grid);\n"
"edit.appendChild(save);\n"
"edit.appendChild(brew);\n"
"art.appendChild(row);\n"
"art.appendChild(edit);\n"
"list.appendChild(art);\n"
"});\n"
"}\n"
"async function loadPresets(){\n"
"await Promise.all(presets.map(async function(p,i){\n"
"try{\n"
"const res=await fetch('/api/tea/'+i);\n"
"if(!res.ok)return;\n"
"const data=await res.json();\n"
"if(data.name)p.name=data.name;\n"
"if(typeof data.temperature==='number')p.temperature=data.temperature;\n"
"if(typeof data.infusion_time==='number')p.infusion_time=data.infusion_time;\n"
"if(data.color)p.color=data.color;\n"
"}catch(e){console.error(e);}\n"
"}));\n"
"renderPresets();\n"
"}\n"
"async function savePreset(i){\n"
"const root=document.getElementById('preset-'+i);\n"
"const name=root.querySelector('.name').value.trim().slice(0,20);\n"
"const temperature=parseInt(root.querySelector('.temp').value,10);\n"
"let mins=parseInt(root.querySelector('.mm').value,10);\n"
"let secs=parseInt(root.querySelector('.ss').value,10);\n"
"if(isNaN(mins))mins=0;\n"
"if(isNaN(secs))secs=0;\n"
"mins=Math.min(14,Math.max(0,mins));\n"
"secs=Math.min(59,Math.max(0,secs));\n"
"if(!name){showToast('Give the preset a name','warning');return;}\n"
"const infusion_time=mins*60+secs;\n"
"try{\n"
"const res=await fetch('/api/tea/'+i,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({name:name,temperature:temperature,infusion_time:infusion_time})});\n"
"if(!res.ok)throw new Error('save');\n"
"presets[i].name=name;\n"
"presets[i].temperature=temperature;\n"
"presets[i].infusion_time=infusion_time;\n"
"selectedTea=i;\n"
"showToast('Preset saved','success');\n"
"renderPresets();\n"
"}catch(e){console.error(e);showToast('Could not save the preset','error');}\n"
"}\n"
"async function brewPreset(i){\n"
"selectedTea=i;\n"
"await startBrew();\n"
"showTab('control');\n"
"}\n"
"async function startBrew(){\n"
"try{\n"
"const res=await fetch('/api/brew',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({tea_index:selectedTea})});\n"
"if(!res.ok)throw new Error('brew');\n"
"showToast('Brewing '+presets[selectedTea].name,'success');\n"
"}catch(e){console.error(e);showToast('Could not start the brew','error');}\n"
"}\n"
"async function stopBrew(){\n"
"try{\n"
"const res=await fetch('/api/brew/stop',{method:'POST'});\n"
"if(!res.ok)throw new Error('stop');\n"
"showToast('Brewing stopped','warning');\n"
"}catch(e){console.error(e);showToast('Could not stop the brew','error');}\n"
"}\n"
"async function setSchedule(){\n"
"const hour=parseInt(document.getElementById('sched-hour').value,10);\n"
"const minute=parseInt(document.getElementById('sched-min').value,10);\n"
"const temp=parseInt(document.getElementById('sched-temp').value,10);\n"
"try{\n"
"const res=await fetch('/api/schedule',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({hour:hour,minute:minute,target_temp:temp,tea_index:selectedTea})});\n"
"if(!res.ok)throw new Error('schedule');\n"
"showToast('Scheduled for '+pad2(hour)+':'+pad2(minute),'success');\n"
"}catch(e){console.error(e);showToast('Could not set the schedule','error');}\n"
"}\n"
"async function cancelSchedule(){\n"
"try{\n"
"const res=await fetch('/api/schedule/cancel',{method:'POST'});\n"
"if(!res.ok)throw new Error('cancel');\n"
"showToast('Schedule cancelled','warning');\n"
"}catch(e){console.error(e);showToast('Could not cancel the schedule','error');}\n"
"}\n"
"async function saveIdle(){\n"
"const pos=parseInt(document.getElementById('idle-pos').value,10);\n"
"try{\n"
"const res=await fetch('/api/settings/idle_position',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({position:pos})});\n"
"if(!res.ok)throw new Error('idle');\n"
"showToast('Idle position saved','success');\n"
"}catch(e){console.error(e);showToast('Could not save the idle position','error');}\n"
"}\n"
"async function goIdle(){\n"
"try{\n"
"const res=await fetch('/api/motor/go_idle',{method:'POST'});\n"
"if(!res.ok)throw new Error('move');\n"
"showToast('Moving to idle','info');\n"
"}catch(e){console.error(e);showToast('Could not move the arm','error');}\n"
"}\n"
"function resetWifi(){\n"
"if(!confirm('Reset WiFi settings? The brewer will restart and open setup again.'))return;\n"
"showToast('Resetting Wi-Fi','warning');\n"
"fetch('/api/wifi/reset',{method:'POST'}).catch(function(e){console.error(e);});\n"
"}\n"
"function noteTemp(v){\n"
"if(typeof v!=='number'||!isFinite(v))return;\n"
"history.push(v);\n"
"if(history.length>GRAPH_MAX)history.shift();\n"
"document.getElementById('temp-graph').dataset.points=String(history.length);\n"
"drawGraph();\n"
"}\n"
"function drawGraph(){\n"
"const canvas=document.getElementById('temp-graph');\n"
"const caption=document.getElementById('graph-caption');\n"
"const dpr=Math.min(window.devicePixelRatio||1,2);\n"
"const w=canvas.clientWidth;\n"
"const h=canvas.clientHeight;\n"
"if(!w||!h)return;\n"
"canvas.width=Math.round(w*dpr);\n"
"canvas.height=Math.round(h*dpr);\n"
"const ctx=canvas.getContext('2d');\n"
"ctx.setTransform(dpr,0,0,dpr,0,0);\n"
"ctx.clearRect(0,0,w,h);\n"
"const pad=8;\n"
"if(history.length<2){\n"
"caption.textContent='The line fills in while this page is open.';\n"
"ctx.strokeStyle='rgba(90,74,58,0.28)';\n"
"ctx.setLineDash([4,6]);\n"
"ctx.beginPath();\n"
"ctx.moveTo(pad,h/2);\n"
"ctx.lineTo(w-pad,h/2);\n"
"ctx.stroke();\n"
"return;\n"
"}\n"
"caption.textContent=history.length<GRAPH_MAX?'This brew, so far':'Last minute';\n"
"  let lo=Math.min.apply(null,history);\n"
"  let hi=Math.max.apply(null,history);\n"
"  const span=Math.max(8,hi-lo);\n"
"  const mid=(hi+lo)/2;\n"
"  lo=mid-span/2-0.8;\n"
"  hi=mid+span/2+0.8;\n"
"  function xAt(i){return pad+(w-pad*2)*(i/(history.length-1));}\n"
"  function yAt(v){const t=(v-lo)/(hi-lo);return pad+(h-pad*2)*(1-Math.max(0,Math.min(1,t)));}\n"
"ctx.beginPath();\n"
"history.forEach(function(v,i){const px=xAt(i);const py=yAt(v);if(i===0)ctx.moveTo(px,py);else ctx.lineTo(px,py);});\n"
"ctx.lineTo(xAt(history.length-1),h-pad);\n"
"ctx.lineTo(xAt(0),h-pad);\n"
"ctx.closePath();\n"
"ctx.fillStyle='rgba(90,74,58,0.12)';\n"
"ctx.fill();\n"
"ctx.beginPath();\n"
"history.forEach(function(v,i){const px=xAt(i);const py=yAt(v);if(i===0)ctx.moveTo(px,py);else ctx.lineTo(px,py);});\n"
"ctx.strokeStyle='#5a4a3a';\n"
"ctx.lineWidth=2.25;\n"
"ctx.lineJoin='round';\n"
"ctx.lineCap='round';\n"
"ctx.setLineDash([]);\n"
"ctx.stroke();\n"
"}\n"
"function updateUI(data){\n"
"sawStatus=true;\n"
"const idx=data.current_tea_index;\n"
"const tea=presets[idx];\n"
"if(tea){\n"
"document.documentElement.style.setProperty('--tea',tea.color);\n"
"document.getElementById('current-tea').textContent=tea.name;\n"
"}else{\n"
"document.getElementById('current-tea').textContent='No preset';\n"
"}\n"
"const stateEl=document.getElementById('brew-state');\n"
"stateEl.textContent=formatState(data.brew_state);\n"
"const tempEl=document.getElementById('temperature');\n"
"const hint=document.getElementById('temp-hint');\n"
"if(typeof data.temperature==='number'&&isFinite(data.temperature)){\n"
"tempEl.classList.remove('is-empty');\n"
"tempEl.innerHTML='<span class=\"temp-num\">'+data.temperature.toFixed(1)+'</span><span class=\"temp-unit\">°C</span>';\n"
"hint.classList.add('hidden');\n"
"noteTemp(data.temperature);\n"
"}\n"
"const prog=document.getElementById('progress-container');\n"
"const btnBrew=document.getElementById('btn-brew');\n"
"const btnStop=document.getElementById('btn-stop');\n"
"const btnSched=document.getElementById('btn-schedule');\n"
"const btnCancel=document.getElementById('btn-cancel-sched');\n"
"const fields=document.getElementById('schedule-fields');\n"
"const busy=document.getElementById('schedule-busy');\n"
"const info=document.getElementById('schedule-info');\n"
"if(data.brew_state==='idle'){\n"
"prog.classList.add('hidden');\n"
"btnBrew.classList.remove('hidden');\n"
"btnStop.classList.add('hidden');\n"
"btnSched.classList.remove('hidden');\n"
"btnCancel.classList.add('hidden');\n"
"fields.classList.remove('hidden');\n"
"busy.classList.add('hidden');\n"
"info.classList.add('hidden');\n"
"}else if(data.brew_state==='scheduled'){\n"
"prog.classList.add('hidden');\n"
"btnBrew.classList.add('hidden');\n"
"btnStop.classList.add('hidden');\n"
"btnSched.classList.add('hidden');\n"
"btnCancel.classList.remove('hidden');\n"
"fields.classList.remove('hidden');\n"
"busy.classList.add('hidden');\n"
"info.classList.remove('hidden');\n"
"document.getElementById('schedule-time').textContent=pad2(data.schedule_hour)+':'+pad2(data.schedule_minute);\n"
"}else{\n"
"prog.classList.remove('hidden');\n"
"document.getElementById('progress-value').textContent=data.progress+'%';\n"
"document.getElementById('progress-bar').style.width=Math.max(0,Math.min(100,data.progress||0))+'%';\n"
"btnBrew.classList.add('hidden');\n"
"btnStop.classList.remove('hidden');\n"
"btnSched.classList.add('hidden');\n"
"btnCancel.classList.add('hidden');\n"
"fields.classList.add('hidden');\n"
"busy.classList.remove('hidden');\n"
"info.classList.add('hidden');\n"
"}\n"
"const bits=[];\n"
"if(data.motor_connected)bits.push('Connected');else bits.push('Not connected');\n"
"bits.push(data.motor_homed?'Homed':'Not homed');\n"
"if(typeof data.motor_position==='number')bits.push('Arm '+data.motor_position.toFixed(0)+'%');\n"
"document.getElementById('motor-line').textContent=bits.join(' · ');\n"
"if(!idleLoaded&&typeof data.idle_position==='number'){\n"
"document.getElementById('idle-pos').value=data.idle_position;\n"
"idleLoaded=true;\n"
"}\n"
"}\n"
"async function pollStatus(){\n"
"try{\n"
"const res=await fetch('/api/status');\n"
"if(!res.ok)throw new Error('status');\n"
"updateUI(await res.json());\n"
"}catch(e){\n"
"console.error(e);\n"
"if(!sawStatus){\n"
"document.getElementById('temp-hint').textContent='Cannot reach the brewer yet.';\n"
"document.getElementById('current-tea').textContent='Status appears when the brewer responds.';\n"
"document.getElementById('motor-line').textContent='Connecting';\n"
"}\n"
"}\n"
"}\n"
"document.getElementById('tab-presets').addEventListener('click',function(){showTab('presets');});\n"
"document.getElementById('tab-control').addEventListener('click',function(){showTab('control');});\n"
"document.getElementById('tab-settings').addEventListener('click',function(){showTab('settings');});\n"
"document.getElementById('btn-brew').addEventListener('click',startBrew);\n"
"document.getElementById('btn-stop').addEventListener('click',stopBrew);\n"
"document.getElementById('btn-schedule').addEventListener('click',setSchedule);\n"
"document.getElementById('btn-cancel-sched').addEventListener('click',cancelSchedule);\n"
"document.getElementById('btn-save-idle').addEventListener('click',saveIdle);\n"
"document.getElementById('btn-go-idle').addEventListener('click',goIdle);\n"
"document.getElementById('btn-reset-wifi').addEventListener('click',resetWifi);\n"
"window.addEventListener('hashchange',function(){showTab(location.hash.replace('#',''),false);});\n"
"window.addEventListener('resize',drawGraph);\n"
"bindPad('sched-hour',23);\n"
"bindPad('sched-min',59);\n"
"renderPresets();\n"
"loadPresets();\n"
"showTab((location.hash||'#presets').replace('#',''),false);\n"
"pollStatus();\n"
"setInterval(pollStatus,1000);\n"
"if('serviceWorker' in navigator&&window.isSecureContext){navigator.serviceWorker.register('/sw.js').catch(function(e){console.error(e);});}\n"
"</script>\n"
"</body>\n"
"</html>\n";

/* ============================================
   API HANDLERS
   ============================================ */

/* Brew state names */
static const char* brew_state_strings[] = {
    "idle",
    "brewing",
    "infusing",
    "teabag_dropoff",
    "scheduled"
};

/* GET /api/status - Get current status */
static esp_err_t status_get_handler(httpd_req_t *req)
{
    cJSON *root = cJSON_CreateObject();
    
    /* Get temperature */
    float obj_temp, amb_temp;
    uart_comm_get_cached_temperature(&obj_temp, &amb_temp);
    cJSON_AddNumberToObject(root, "temperature", obj_temp);
    cJSON_AddNumberToObject(root, "ambient_temp", amb_temp);
    
    /* Get motor status */
    motor_status_t motor_status;
    uart_comm_get_cached_status(&motor_status);
    cJSON_AddBoolToObject(root, "motor_connected", motor_status.is_connected);
    cJSON_AddBoolToObject(root, "motor_homed", motor_status.is_homed);
    cJSON_AddBoolToObject(root, "motor_calibrated", motor_status.is_calibrated);
    cJSON_AddNumberToObject(root, "motor_position", motor_status.position_percent);
    
    /* Get pot presence */
    bool pot_present;
    uint16_t pot_distance;
    uart_comm_get_cached_pot_presence(&pot_present, &pot_distance);
    cJSON_AddBoolToObject(root, "pot_present", pot_present);
    cJSON_AddNumberToObject(root, "pot_distance", pot_distance);
    
    /* Get current tea index */
    extern uint8_t current_tea_index;
    cJSON_AddNumberToObject(root, "current_tea_index", current_tea_index);
    
    /* Get actual brew state from ui_events */
    web_brew_state_t brew_state = ui_get_brew_state();
    cJSON_AddStringToObject(root, "brew_state", brew_state_strings[brew_state]);
    
    /* Get brew progress */
    uint8_t progress = ui_get_brew_progress();
    cJSON_AddNumberToObject(root, "progress", progress);
    
    /* Get schedule info from settings */
    sys_param_t *params = settings_get_parameter();
    cJSON_AddNumberToObject(root, "schedule_hour", params->schedule_hour);
    cJSON_AddNumberToObject(root, "schedule_minute", params->schedule_minute);
    cJSON_AddNumberToObject(root, "schedule_target_temp", params->schedule_target_temp);
    
    cJSON_AddNumberToObject(root, "idle_position", settings_get_idle_position());
    
    char *json_str = cJSON_Print(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, json_str);
    
    free(json_str);
    cJSON_Delete(root);
    
    return ESP_OK;
}

/* GET /api/tea/:index - Get tea settings */
static esp_err_t tea_get_handler(httpd_req_t *req)
{
    /* Get tea index from URI */
    const char *uri = req->uri;
    int tea_index = 0;
    const char *idx_str = strrchr(uri, '/');
    if (idx_str) {
        tea_index = atoi(idx_str + 1);
    }
    
    if (tea_index < 0 || tea_index >= MAX_TEA_TYPES) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid tea index");
        return ESP_FAIL;
    }
    
    cJSON *root = cJSON_CreateObject();
    cJSON_AddStringToObject(root, "name", settings_get_tea_name((uint8_t)tea_index));
    cJSON_AddStringToObject(root, "color", tea_colors_hex[tea_index]);
    cJSON_AddNumberToObject(root, "temperature", settings_get_tea_temperature(tea_index));
    cJSON_AddNumberToObject(root, "infusion_time", settings_get_tea_infusion_time(tea_index));
    
    char *json_str = cJSON_Print(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, json_str);
    
    free(json_str);
    cJSON_Delete(root);
    
    return ESP_OK;
}

/* POST /api/tea/:index - Set tea settings */
static esp_err_t tea_post_handler(httpd_req_t *req)
{
    /* Get tea index from URI */
    const char *uri = req->uri;
    int tea_index = 0;
    const char *idx_str = strrchr(uri, '/');
    if (idx_str) {
        tea_index = atoi(idx_str + 1);
    }
    
    if (tea_index < 0 || tea_index >= MAX_TEA_TYPES) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid tea index");
        return ESP_FAIL;
    }
    
    /* Read request body */
    char buf[256];
    int ret = httpd_req_recv(req, buf, sizeof(buf) - 1);
    if (ret <= 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "No data");
        return ESP_FAIL;
    }
    buf[ret] = '\0';
    
    cJSON *root = cJSON_Parse(buf);
    if (!root) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }
    
    cJSON *temp = cJSON_GetObjectItem(root, "temperature");
    cJSON *infusion = cJSON_GetObjectItem(root, "infusion_time");
    cJSON *name = cJSON_GetObjectItem(root, "name");

    if (name && cJSON_IsString(name) && name->valuestring) {
        settings_set_tea_name((uint8_t)tea_index, name->valuestring);
    }
    
    if (temp && cJSON_IsNumber(temp)) {
        settings_set_tea_temperature(tea_index, (uint8_t)temp->valueint);
    }
    
    if (infusion && cJSON_IsNumber(infusion)) {
        settings_set_tea_infusion_time(tea_index, (uint16_t)infusion->valueint);
    }
    
    cJSON_Delete(root);
    
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    
    return ESP_OK;
}

/* POST /api/brew - Start brewing */
static esp_err_t brew_post_handler(httpd_req_t *req)
{
    char buf[128];
    int ret = httpd_req_recv(req, buf, sizeof(buf) - 1);
    if (ret <= 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "No data");
        return ESP_FAIL;
    }
    buf[ret] = '\0';
    
    cJSON *root = cJSON_Parse(buf);
    if (!root) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }
    
    cJSON *tea_idx = cJSON_GetObjectItem(root, "tea_index");
    if (tea_idx && cJSON_IsNumber(tea_idx)) {
        current_tea_index = (uint8_t)tea_idx->valueint;
    }
    
    cJSON_Delete(root);
    
    /* Start brewing via the same path as UI */
    ESP_LOGI(TAG, "Web: Starting brew for tea %d", current_tea_index);
    
    /* Call brewNow from ui_events - this will handle the full brewing sequence */
    brewNow(NULL);
    
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    
    return ESP_OK;
}

/* POST /api/brew/stop - Stop brewing */
static esp_err_t brew_stop_handler(httpd_req_t *req)
{
    ESP_LOGI(TAG, "Web: Stopping brew");
    
    /* Call stopBrewing from ui_events */
    stopBrewing(NULL);
    
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    
    return ESP_OK;
}

/* POST /api/schedule - Set schedule */
static esp_err_t schedule_post_handler(httpd_req_t *req)
{
    char buf[256];
    int ret = httpd_req_recv(req, buf, sizeof(buf) - 1);
    if (ret <= 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "No data");
        return ESP_FAIL;
    }
    buf[ret] = '\0';
    
    cJSON *root = cJSON_Parse(buf);
    if (!root) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }
    
    cJSON *hour = cJSON_GetObjectItem(root, "hour");
    cJSON *minute = cJSON_GetObjectItem(root, "minute");
    cJSON *target_temp = cJSON_GetObjectItem(root, "target_temp");
    cJSON *tea_idx = cJSON_GetObjectItem(root, "tea_index");
    
    if (!hour || !minute || !target_temp || !tea_idx) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing parameters");
        return ESP_FAIL;
    }
    
    current_tea_index = (uint8_t)tea_idx->valueint;
    
    ESP_LOGI(TAG, "Web: Setting schedule for %02d:%02d, target %d°C, tea %d",
             hour->valueint, minute->valueint, target_temp->valueint, current_tea_index);
    
    ui_start_schedule_brew((uint8_t)hour->valueint, (uint8_t)minute->valueint, (uint8_t)target_temp->valueint);
    
    cJSON_Delete(root);
    
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    
    return ESP_OK;
}

/* POST /api/schedule/cancel - Cancel schedule */
static esp_err_t schedule_cancel_handler(httpd_req_t *req)
{
    ESP_LOGI(TAG, "Web: Cancelling schedule");
    
    ui_cancel_schedule_brew();
    
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    
    return ESP_OK;
}

/* POST /api/settings/idle_position - Set idle position */
static esp_err_t idle_position_handler(httpd_req_t *req)
{
    char buf[128];
    int ret = httpd_req_recv(req, buf, sizeof(buf) - 1);
    if (ret <= 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "No data");
        return ESP_FAIL;
    }
    buf[ret] = '\0';
    
    cJSON *root = cJSON_Parse(buf);
    if (!root) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }
    
    cJSON *pos = cJSON_GetObjectItem(root, "position");
    if (pos && cJSON_IsNumber(pos)) {
        int position = pos->valueint;
        if (position >= 0 && position <= 100) {
            settings_set_idle_position(position);
            ESP_LOGI(TAG, "Web: Set idle position to %d%%", position);
        }
    }
    
    cJSON_Delete(root);
    
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    
    return ESP_OK;
}

/* GET / - Dashboard HTML */
static esp_err_t dashboard_get_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    httpd_resp_send(req, DASHBOARD_HTML, sizeof(DASHBOARD_HTML) - 1);
    return ESP_OK;
}

/* Installable web app: manifest, icons, and a tiny service worker.
 * The worker does not cache pages, so a firmware update is what the phone loads next. */
static const char WEB_MANIFEST[] =
"{"
"\"name\":\"Automated Tea Brewer\","
"\"short_name\":\"Tea Brewer\","
"\"start_url\":\"/\","
"\"scope\":\"/\","
"\"display\":\"standalone\","
"\"orientation\":\"portrait\","
"\"background_color\":\"#f6f0e6\","
"\"theme_color\":\"#f6f0e6\","
"\"icons\":["
"{\"src\":\"/icon-192.png\",\"sizes\":\"192x192\",\"type\":\"image/png\",\"purpose\":\"any\"},"
"{\"src\":\"/icon-512.png\",\"sizes\":\"512x512\",\"type\":\"image/png\",\"purpose\":\"any\"},"
"{\"src\":\"/icon-512.png\",\"sizes\":\"512x512\",\"type\":\"image/png\",\"purpose\":\"maskable\"}"
"]"
"}";

static const char WEB_SW[] =
"self.addEventListener('install',function(){self.skipWaiting();});"
"self.addEventListener('activate',function(e){e.waitUntil(self.clients.claim());});"
"self.addEventListener('fetch',function(){});";

static esp_err_t manifest_get_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "application/manifest+json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
    return httpd_resp_send(req, WEB_MANIFEST, sizeof(WEB_MANIFEST) - 1);
}

static esp_err_t sw_get_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "application/javascript");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
    return httpd_resp_send(req, WEB_SW, sizeof(WEB_SW) - 1);
}

static esp_err_t icon_192_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "image/png");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
    return httpd_resp_send(req, (const char *)WEB_ICON_192, WEB_ICON_192_LEN);
}

static esp_err_t icon_512_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "image/png");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
    return httpd_resp_send(req, (const char *)WEB_ICON_512, WEB_ICON_512_LEN);
}

/* ============================================
   SERVER INITIALIZATION
   ============================================ */

static const httpd_uri_t uri_dashboard = {
    .uri = "/",
    .method = HTTP_GET,
    .handler = dashboard_get_handler,
    .user_ctx = NULL
};

static const httpd_uri_t uri_manifest = {
    .uri = "/manifest.webmanifest",
    .method = HTTP_GET,
    .handler = manifest_get_handler,
    .user_ctx = NULL
};

static const httpd_uri_t uri_sw = {
    .uri = "/sw.js",
    .method = HTTP_GET,
    .handler = sw_get_handler,
    .user_ctx = NULL
};

static const httpd_uri_t uri_icon_192 = {
    .uri = "/icon-192.png",
    .method = HTTP_GET,
    .handler = icon_192_handler,
    .user_ctx = NULL
};

static const httpd_uri_t uri_icon_512 = {
    .uri = "/icon-512.png",
    .method = HTTP_GET,
    .handler = icon_512_handler,
    .user_ctx = NULL
};

static const httpd_uri_t uri_status = {
    .uri = "/api/status",
    .method = HTTP_GET,
    .handler = status_get_handler,
    .user_ctx = NULL
};

static const httpd_uri_t uri_tea_0 = { .uri = "/api/tea/0", .method = HTTP_GET, .handler = tea_get_handler, .user_ctx = NULL };
static const httpd_uri_t uri_tea_1 = { .uri = "/api/tea/1", .method = HTTP_GET, .handler = tea_get_handler, .user_ctx = NULL };
static const httpd_uri_t uri_tea_2 = { .uri = "/api/tea/2", .method = HTTP_GET, .handler = tea_get_handler, .user_ctx = NULL };
static const httpd_uri_t uri_tea_3 = { .uri = "/api/tea/3", .method = HTTP_GET, .handler = tea_get_handler, .user_ctx = NULL };
static const httpd_uri_t uri_tea_4 = { .uri = "/api/tea/4", .method = HTTP_GET, .handler = tea_get_handler, .user_ctx = NULL };
static const httpd_uri_t uri_tea_5 = { .uri = "/api/tea/5", .method = HTTP_GET, .handler = tea_get_handler, .user_ctx = NULL };

static const httpd_uri_t uri_tea_post_0 = { .uri = "/api/tea/0", .method = HTTP_POST, .handler = tea_post_handler, .user_ctx = NULL };
static const httpd_uri_t uri_tea_post_1 = { .uri = "/api/tea/1", .method = HTTP_POST, .handler = tea_post_handler, .user_ctx = NULL };
static const httpd_uri_t uri_tea_post_2 = { .uri = "/api/tea/2", .method = HTTP_POST, .handler = tea_post_handler, .user_ctx = NULL };
static const httpd_uri_t uri_tea_post_3 = { .uri = "/api/tea/3", .method = HTTP_POST, .handler = tea_post_handler, .user_ctx = NULL };
static const httpd_uri_t uri_tea_post_4 = { .uri = "/api/tea/4", .method = HTTP_POST, .handler = tea_post_handler, .user_ctx = NULL };
static const httpd_uri_t uri_tea_post_5 = { .uri = "/api/tea/5", .method = HTTP_POST, .handler = tea_post_handler, .user_ctx = NULL };

static const httpd_uri_t uri_brew = {
    .uri = "/api/brew",
    .method = HTTP_POST,
    .handler = brew_post_handler,
    .user_ctx = NULL
};

static const httpd_uri_t uri_brew_stop = {
    .uri = "/api/brew/stop",
    .method = HTTP_POST,
    .handler = brew_stop_handler,
    .user_ctx = NULL
};

static const httpd_uri_t uri_schedule = {
    .uri = "/api/schedule",
    .method = HTTP_POST,
    .handler = schedule_post_handler,
    .user_ctx = NULL
};

static const httpd_uri_t uri_schedule_cancel = {
    .uri = "/api/schedule/cancel",
    .method = HTTP_POST,
    .handler = schedule_cancel_handler,
    .user_ctx = NULL
};

static const httpd_uri_t uri_idle_position = {
    .uri = "/api/settings/idle_position",
    .method = HTTP_POST,
    .handler = idle_position_handler,
    .user_ctx = NULL
};

/* POST /api/motor/go_idle - Move motor to idle position */
static esp_err_t go_idle_handler(httpd_req_t *req)
{
    int idle_pos = settings_get_idle_position();
    ESP_LOGI(TAG, "Web: Moving motor to idle position: %d%%", idle_pos);
    uart_comm_move_to_percent((float)idle_pos);
    
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"status\":\"ok\"}");
    
    return ESP_OK;
}

static const httpd_uri_t uri_go_idle = {
    .uri = "/api/motor/go_idle",
    .method = HTTP_POST,
    .handler = go_idle_handler,
    .user_ctx = NULL
};

/* POST /api/wifi/reset - Reset WiFi and restart to AP mode */
static esp_err_t wifi_reset_handler(httpd_req_t *req)
{
    ESP_LOGI(TAG, "Web: WiFi reset requested");
    
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"status\":\"ok\",\"message\":\"Restarting...\"}");
    
    /* Delay to allow response to be sent */
    vTaskDelay(pdMS_TO_TICKS(500));
    
    wifi_config_reset();
    esp_restart();
    
    return ESP_OK;
}

static const httpd_uri_t uri_wifi_reset = {
    .uri = "/api/wifi/reset",
    .method = HTTP_POST,
    .handler = wifi_reset_handler,
    .user_ctx = NULL
};

esp_err_t webserver_init(void)
{
    if (server != NULL) {
        ESP_LOGW(TAG, "Web server already running");
        return ESP_OK;
    }
    
    /* Initialize mDNS */
    esp_err_t mdns_ret = mdns_init();
    if (mdns_ret == ESP_OK) {
        mdns_hostname_set("teabrewer");
        mdns_instance_name_set("Tea Brewer Dashboard");
        mdns_service_add(NULL, "_http", "_tcp", 80, NULL, 0);
        ESP_LOGI(TAG, "mDNS initialized: teabrewer.local");
    } else {
        ESP_LOGW(TAG, "mDNS init failed: %s", esp_err_to_name(mdns_ret));
    }
    
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.max_uri_handlers = 32;
    config.stack_size = 8192;
    config.lru_purge_enable = true;
    
    ESP_LOGI(TAG, "Starting web server on port %d", config.server_port);
    
    esp_err_t ret = httpd_start(&server, &config);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start web server: %s", esp_err_to_name(ret));
        return ret;
    }
    
    /* Register URI handlers */
    httpd_register_uri_handler(server, &uri_dashboard);
    httpd_register_uri_handler(server, &uri_manifest);
    httpd_register_uri_handler(server, &uri_sw);
    httpd_register_uri_handler(server, &uri_icon_192);
    httpd_register_uri_handler(server, &uri_icon_512);
    httpd_register_uri_handler(server, &uri_status);
    
    httpd_register_uri_handler(server, &uri_tea_0);
    httpd_register_uri_handler(server, &uri_tea_1);
    httpd_register_uri_handler(server, &uri_tea_2);
    httpd_register_uri_handler(server, &uri_tea_3);
    httpd_register_uri_handler(server, &uri_tea_4);
    httpd_register_uri_handler(server, &uri_tea_5);
    
    httpd_register_uri_handler(server, &uri_tea_post_0);
    httpd_register_uri_handler(server, &uri_tea_post_1);
    httpd_register_uri_handler(server, &uri_tea_post_2);
    httpd_register_uri_handler(server, &uri_tea_post_3);
    httpd_register_uri_handler(server, &uri_tea_post_4);
    httpd_register_uri_handler(server, &uri_tea_post_5);
    
    httpd_register_uri_handler(server, &uri_brew);
    httpd_register_uri_handler(server, &uri_brew_stop);
    httpd_register_uri_handler(server, &uri_schedule);
    httpd_register_uri_handler(server, &uri_schedule_cancel);
    httpd_register_uri_handler(server, &uri_idle_position);
    httpd_register_uri_handler(server, &uri_go_idle);
    httpd_register_uri_handler(server, &uri_wifi_reset);
    
    ESP_LOGI(TAG, "Web server started successfully");
    
    return ESP_OK;
}

esp_err_t webserver_stop(void)
{
    if (server == NULL) {
        return ESP_OK;
    }
    
    esp_err_t ret = httpd_stop(server);
    server = NULL;
    
    ESP_LOGI(TAG, "Web server stopped");
    
    return ret;
}

bool webserver_is_running(void)
{
    return server != NULL;
}
