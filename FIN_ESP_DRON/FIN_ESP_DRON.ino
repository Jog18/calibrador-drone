
//// Mario Aguilera Ruiz
//// CICESE 2024

//// Code for ESP32 board connected to quadcopter
//// Corregido para ESP32 Arduino core 3.x

#include <esp_now.h>
#include <WiFi.h>

//variables declaration

uint8_t PIDitems[30] = {22,20,30,22,20,30,80,40,0,50,0,0,15,0,0,34,14,53,25,33,83,20,0,0,40,0,0,120,45,1}; //PID default values
uint8_t pid_len = 30;         //longitud del bloque PID que reporta la Skyline32 (se ajusta al leerlo)
bool pid_leido = false;       //true cuando ya se leyeron los PID reales de la Skyline32 (antes NO se escribe nada)
#define PITCH_IGUAL_A_ROLL 1  //1: pitch usa los mismos P,I,D de roll que manda la interfaz; 0: pitch no se toca
long startTime, elapsedTime, startTime2, elapsedTime2;
bool flag=0;
int16_t roll, pitch, yaw, arm, thr, rolld, pitchd, p_roll, i_roll, d_roll, yawd;

// ---------------- Failsafe ----------------
// Si no llega ningun comando de la PC en FAILSAFE_MS, se desarma y el throttle va a 0.
// Despues de un failsafe con el dron armado, no se vuelve a armar hasta que la
// interfaz mande arm=0 (evita que re-arme solo con el throttle arriba al volver el enlace).
#define FAILSAFE_MS 500
volatile uint32_t t_ultimo_cmd = 0;     // millis() del ultimo comando valido
volatile bool hay_cmd = false;          // true despues del primer comando recibido
bool bloqueo_rearme = false;

// Comandos tal como llegan de la PC (los escribe el callback de ESP-NOW)
volatile int16_t cmd_arm = 0, cmd_thr = 0, cmd_rolld = 0, cmd_pitchd = 0, cmd_yawd = 0;
// PID pedidos por la interfaz. P < 0 significa "no tocar los PID del FC".
volatile int16_t cmd_p = -1, cmd_i = -1, cmd_d = -1;
bool pid_override = false;              // true si la interfaz pidio PID propios
int16_t pid_fc[3] = {-1, -1, -1};       // PID de roll ORIGINALES leidos de la Skyline32
uint8_t pid_original[30];               // bloque PID completo original (para restaurarlo)
bool restaurar_pid = false;             // escribir una vez el bloque original en la Skyline32

// Bits del campo "arm" en la telemetria (dron -> PC)
#define ST_ARMADO      0x01   // salida de ARM en alto
#define ST_ENLACE_OK   0x02   // llegan comandos de la PC (sin failsafe)
#define ST_PID_LEIDO   0x04   // se leyeron los PID de la Skyline32
#define ST_PID_OVERRIDE 0x08  // se estan escribiendo los PID de la interfaz
#define ST_BLOQUEO     0x10   // re-armado bloqueado tras failsafe (manda arm=0 para liberar)
#define ST_FW_ECO      0x80   // firmware con eco de comandos (si falta: firmware viejo)
int ch1, ch2, ch3, ch4, ch5; //variables for PWM outputs

//PWM output pins
#define PIN_ROLL  27
#define PIN_PITCH 26
#define PIN_THR   25
#define PIN_YAW   33
#define PIN_ARM   32

//commands for MSP protocol
#define MSP_attitude 108
#define MSP_pid 112
#define MSP_set_pid 202

// ============================================================
//  >>> AQUI VA LA MAC DE LA ESP32 CONECTADA A LA PC <<<
//  (NO es la de esta placa, es la de la otra ESP32)
//  Ejemplo: si la MAC es AA:BB:CC:DD:EE:FF
//  queda:   {0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF}
// ============================================================
uint8_t esp32_pc_mac[] = {0x04, 0xB2, 0x47, 0x97, 0x77, 0xA0}; 

// ============================================================
//  >>> MAC DE LA 3RA ESP32 (la conectada a la 2da PC, visor 3D) <<<
//  Mientras este en {0,0,0,0,0,0} el envio al visor queda desactivado.
// ============================================================
uint8_t esp32_visor_mac[] = {0xA0, 0xB7, 0x65, 0x14, 0x3E, 0xF4}; 
bool visor_activo = false;

// Paquetes ignorados porque no venian de la ESP de la PC (para diagnostico)
volatile uint32_t paquetes_ajenos = 0;
uint8_t mac_ajena[6];

//Structure for ESP-NOW messages
struct esp_now_msg{
  int16_t roll;
  int16_t pitch;
  int16_t yaw;
  int16_t arm;
  int16_t thr;
  int16_t rolld;
  int16_t pitchd;
  int16_t p_roll;
  int16_t i_roll;
  int16_t d_roll;
  int16_t yawd;      // comando de yaw (-50..50), 0 = sin giro
};

//function for initializing ESP-NOW protocol
void InitESPNow() {
  if (esp_now_init() == ESP_OK) {
    Serial.println("ESPNow Init Success");
  }
  else {
    Serial.println("ESPNow Init Failed");
    ESP.restart();
  }
}

//function to send messages using ESP-NOW protocol
void enviar(esp_now_msg msg){
  // NULL = envia a todos los peers registrados (ESP-PC y, si esta activo, el visor)
  esp_err_t result = esp_now_send(NULL, (uint8_t*) &msg, sizeof(msg));
}

//callback function to receive ESP-NOW messages
//(firma nueva del core 3.x: recibe esp_now_recv_info_t en lugar de la MAC)
//Solo acepta comandos de la ESP de la PC: cualquier otra placa que transmita se ignora.
void OnDataRecv(const esp_now_recv_info_t *info, const uint8_t *datas, int data_len) {
  if (data_len < (int)sizeof(esp_now_msg)) return;  // ignora paquetes incompletos
  if (memcmp(info->src_addr, esp32_pc_mac, 6) != 0) {
    memcpy(mac_ajena, info->src_addr, 6);
    paquetes_ajenos++;
    return;
  }

  esp_now_msg msg_rec;
  memcpy(&msg_rec, datas, sizeof(msg_rec));
  cmd_arm = msg_rec.arm;
  cmd_thr = msg_rec.thr;
  cmd_rolld = msg_rec.rolld;
  cmd_pitchd = msg_rec.pitchd;
  cmd_yawd = msg_rec.yawd;
  cmd_p = msg_rec.p_roll;
  cmd_i = msg_rec.i_roll;
  cmd_d = msg_rec.d_roll;
  t_ultimo_cmd = millis();
  hay_cmd = true;
}

//function to send MSP commands to the Flight Controller
void sendMSP(uint8_t cmd, uint8_t *data1, uint8_t n_bytes) {
    uint8_t checksum = 0;
    Serial2.write((const uint8_t *) "$M<", 3);
    Serial2.write(n_bytes);
    checksum ^= n_bytes;
    Serial2.write(cmd);
    checksum ^= cmd;
    Serial2.write(checksum);
}

//Lee una respuesta MSP completa. Descarta las tramas que no sean la esperada
//(por ejemplo el "ok" que manda la Skyline32 despues de setPID) y verifica el checksum.
//Devuelve la longitud del payload, o -1 si no llego una trama valida a tiempo.
int leerMSP(uint8_t cmd_esperado, uint8_t *buf, uint8_t max_len, uint16_t timeout_ms) {
  uint8_t estado = 0;   // 0:'$'  1:'M'  2:'>'  3:largo  4:comando  5:datos  6:checksum
  uint8_t len = 0, cmd = 0, idx = 0, chk = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < timeout_ms) {
    if (!Serial2.available()) continue;
    uint8_t c = Serial2.read();
    switch (estado) {
      case 0: if (c == '$') estado = 1; break;
      case 1: estado = (c == 'M') ? 2 : 0; break;
      case 2: estado = (c == '>') ? 3 : 0; break;
      case 3: len = c; chk = c; idx = 0; estado = 4; break;
      case 4: cmd = c; chk ^= c; estado = (len > 0) ? 5 : 6; break;
      case 5:
        chk ^= c;
        if (idx < max_len) buf[idx] = c;
        idx++;
        if (idx >= len) estado = 6;
        break;
      case 6:
        if (c == chk && cmd == cmd_esperado && len <= max_len) return len;
        estado = (c == '$') ? 1 : 0;   // trama distinta o con error: sigue buscando
        break;
    }
  }
  return -1;
}

//Pide y lee la actitud (roll y pitch en decimas de grado, yaw en grados)
void leerActitud() {
  uint8_t buf[6];
  while (Serial2.available()) Serial2.read();   // limpia restos de respuestas anteriores
  sendMSP(MSP_attitude, NULL, 0);
  if (leerMSP(MSP_attitude, buf, 6, 25) == 6) {
    roll  = (int16_t)(buf[0] | (buf[1] << 8));
    pitch = (int16_t)(buf[2] | (buf[3] << 8));
    yaw   = (int16_t)(buf[4] | (buf[5] << 8));
  }
}

//Lee los PID que tiene la Skyline32 y los guarda en PIDitems. Devuelve true si lo logro.
bool leerPIDdelFC() {
  uint8_t buf[30];
  while (Serial2.available()) Serial2.read();
  sendMSP(MSP_pid, NULL, 0);
  int n = leerMSP(MSP_pid, buf, 30, 100);
  if (n >= 3) {
    memcpy(PIDitems, buf, n);
    memcpy(pid_original, buf, n);
    pid_len = n;
    pid_fc[0] = buf[0];   // se guardan los originales para reportarlos a la interfaz
    pid_fc[1] = buf[1];
    pid_fc[2] = buf[2];
    return true;
  }
  return false;
}

//Envia los PID a la Skyline32 (los del FC, con roll/pitch reemplazados por los de la interfaz)
void setPID(){
  uint8_t tmp[30];
  uint8_t n = pid_len;
  memcpy(tmp, PIDitems, n);   // copia para que el callback no los cambie a la mitad del envio
  uint8_t checksum = n ^ MSP_set_pid;
  for (uint8_t i = 0; i < n; i++) {
    checksum ^= tmp[i];
  }
  Serial2.write('$');
  Serial2.write('M');
  Serial2.write('<');
  Serial2.write(n);
  Serial2.write(MSP_set_pid);
  for (uint8_t i = 0; i < n; i++) {
    Serial2.write(tmp[i]);
  }
  Serial2.write(checksum);
}

void setup() {
  Serial.begin(115200);
  Serial2.begin(115200, SERIAL_8N1, 16, 17);  //Configure Serial Communication on GPIO 16 and 17

  //ESP-NOW setup
  WiFi.mode(WIFI_STA);
  InitESPNow();

  esp_now_peer_info_t peer;
  memset(&peer, 0, sizeof(peer));   // inicializa toda la estructura en cero
  peer.channel = 0;                 // 0 = usa el canal actual del WiFi
  peer.encrypt = false;
  memcpy(peer.peer_addr, esp32_pc_mac, 6);
  if (esp_now_add_peer(&peer) != ESP_OK) {
    Serial.println("Error al agregar el peer (revisa la MAC)");
  }
  Serial.print("MAC de esta placa (ESP del dron): ");
  Serial.println(WiFi.macAddress());   // debe coincidir con esp32_dron_mac[] de FIN_ESP_PC.ino
  //3ra ESP (visor 3D en la 2da PC): solo si se configuro su MAC
  for (int i = 0; i < 6; i++) {
    if (esp32_visor_mac[i] != 0) visor_activo = true;
  }
  if (visor_activo) {
    memcpy(peer.peer_addr, esp32_visor_mac, 6);
    if (esp_now_add_peer(&peer) != ESP_OK) {
      Serial.println("Error al agregar el peer del visor (revisa la MAC)");
    }
  }

  esp_now_register_recv_cb(OnDataRecv);

  //PWM outputs configuration (core 3.x: ledcAttach(pin, frecuencia, resolucion))
  ledcAttach(PIN_ROLL,  50, 12);  //OutROLL
  ledcAttach(PIN_PITCH, 50, 12);  //OutPITCH
  ledcAttach(PIN_THR,   50, 12);  //OutTHR
  ledcAttach(PIN_YAW,   50, 12);  //OutYAW
  ledcAttach(PIN_ARM,   50, 12);  //On/off

  //start timers
  startTime=millis();
  startTime2=millis();
}

//Aplica el failsafe y copia los comandos recibidos a las variables que usa el loop
void actualizarComandos() {
  bool enlace_ok = hay_cmd && (millis() - t_ultimo_cmd < FAILSAFE_MS);
  int16_t a = cmd_arm, t = cmd_thr, r = cmd_rolld, pd = cmd_pitchd, y = cmd_yawd;

  if (!enlace_ok) {
    if (arm == 1 && !bloqueo_rearme) {
      bloqueo_rearme = true;
      Serial.println("FAILSAFE: sin comandos de la PC, se desarma");
    }
    a = 0; t = 0; r = 0; pd = 0; y = 0;
  } else if (bloqueo_rearme) {
    if (a == 0) {
      bloqueo_rearme = false;          // la interfaz ya mando desarmar: se libera
    } else {
      a = 0; t = 0;                    // sigue bloqueado hasta ver arm=0
    }
  }

  arm = a;
  thr = constrain((int)t, 0, 100);
  rolld = constrain((int)r, -50, 50);
  pitchd = constrain((int)pd, -50, 50);
  yawd = constrain((int)y, -50, 50);

  //PID: solo si la interfaz los pide (P >= 0). Si no, se respetan los del FC.
  int16_t p = cmd_p, i = cmd_i, d = cmd_d;
  if (enlace_ok && p >= 0 && i >= 0 && d >= 0) {
    PIDitems[0] = constrain((int)p, 0, 255);
    PIDitems[1] = constrain((int)i, 0, 255);
    PIDitems[2] = constrain((int)d, 0, 255);
#if PITCH_IGUAL_A_ROLL
    PIDitems[3] = PIDitems[0];
    PIDitems[4] = PIDitems[1];
    PIDitems[5] = PIDitems[2];
#endif
    pid_override = true;
  } else if (enlace_ok && pid_override) {
    //La interfaz dejo de pedir PID propios: se regresan los originales del FC (una vez)
    pid_override = false;
    if (pid_leido) {
      memcpy(PIDitems, pid_original, pid_len);
      restaurar_pid = true;
    }
  }
}

void loop() {
  actualizarComandos();

  //calculate desired PWM outputs
  ch1 = round(((rolld+50) * 205) / 100 + 205);
  ch2 = round(((pitchd+50) * 205) / 100 + 205);
  ch3 = round((thr-0)*(410 - 205)/(100 - 0) + 205);
  ch4 = ((yawd + 50) * 205) / 100 + 205;          // yawd = 0 -> 307 (neutro)
  if(arm == 1){
    ch5 = 410;
  }
  else{
    ch5 = 205;
  }

  //write desired PWM outputs (core 3.x: ledcWrite recibe el pin, no el canal)
  ledcWrite(PIN_ROLL,  ch1);
  ledcWrite(PIN_PITCH, ch2);
  ledcWrite(PIN_THR,   ch3);
  ledcWrite(PIN_YAW,   ch4);
  ledcWrite(PIN_ARM,   ch5);

  //Leer la actitud cada 60 ms y mandarla por ESP-NOW (a la PC y al visor),
  //junto con el ECO de lo que el dron esta aplicando de verdad.
  if (millis() - startTime >= 60) {
    leerActitud();

    bool enlace_ok = hay_cmd && (millis() - t_ultimo_cmd < FAILSAFE_MS);
    esp_now_msg msg;
    memset(&msg, 0, sizeof(msg));
    msg.roll = roll;
    msg.pitch = pitch;
    msg.yaw = yaw;
    msg.arm = ST_FW_ECO
            | (arm == 1      ? ST_ARMADO : 0)
            | (enlace_ok     ? ST_ENLACE_OK : 0)
            | (pid_leido     ? ST_PID_LEIDO : 0)
            | (pid_override  ? ST_PID_OVERRIDE : 0)
            | (bloqueo_rearme ? ST_BLOQUEO : 0);
    msg.thr = thr;
    msg.rolld = rolld;
    msg.pitchd = pitchd;
    msg.yawd = yawd;
    //PID de roll: los que se estan escribiendo (override) o los originales del FC (-1 si aun no se leen)
    msg.p_roll = pid_override ? PIDitems[0] : pid_fc[0];
    msg.i_roll = pid_override ? PIDitems[1] : pid_fc[1];
    msg.d_roll = pid_override ? PIDitems[2] : pid_fc[2];
    enviar(msg);
    startTime = millis();
  }

  //Cada 500 ms: primero se leen los PID de la Skyline32; despues, SOLO si la interfaz
  //pidio PID propios, se actualizan los de roll (y pitch). Todo lo demas queda como esta.
  if (millis() - startTime2 >= 500) {
    if (!pid_leido) {
      pid_leido = leerPIDdelFC();
      if (pid_leido) {
        Serial.print("PID leidos de la Skyline32, bytes: ");
        Serial.print(pid_len);
        Serial.print("  roll P/I/D = ");
        Serial.print(pid_fc[0]); Serial.print("/");
        Serial.print(pid_fc[1]); Serial.print("/");
        Serial.println(pid_fc[2]);
      } else {
        static bool avisado = false;
        if (!avisado) {
          Serial.println("Esperando PID de la Skyline32 (revisa TX/RX)");
          avisado = true;
        }
      }
    } else if (pid_override || restaurar_pid) {
      setPID();
      if (restaurar_pid) {
        restaurar_pid = false;
        Serial.println("PID originales de la Skyline32 restaurados");
      }
    }

    //Diagnostico por el monitor serial (115200) de esta placa, 2 veces por segundo
    Serial.print("cmd arm="); Serial.print(arm);
    Serial.print(" thr="); Serial.print(thr);
    Serial.print(" roll_d="); Serial.print(rolld);
    Serial.print(" pitch_d="); Serial.print(pitchd);
    Serial.print(" yaw_d="); Serial.print(yawd);
    Serial.print(" PID="); Serial.print(PIDitems[0]); Serial.print("/");
    Serial.print(PIDitems[1]); Serial.print("/"); Serial.print(PIDitems[2]);
    Serial.print(pid_override ? " (interfaz)" : " (FC)");
    bool enlace_ok = hay_cmd && (millis() - t_ultimo_cmd < FAILSAFE_MS);
    Serial.print(enlace_ok ? "  enlace OK" : "  SIN COMANDOS (failsafe)");
    if (bloqueo_rearme) Serial.print("  [re-armado bloqueado: desarma en la interfaz]");
    Serial.println();
    if (paquetes_ajenos > 0) {
      char m[18];
      sprintf(m, "%02X:%02X:%02X:%02X:%02X:%02X", mac_ajena[0], mac_ajena[1], mac_ajena[2],
              mac_ajena[3], mac_ajena[4], mac_ajena[5]);
      Serial.print("AVISO: ");
      Serial.print(paquetes_ajenos);
      Serial.print(" paquete(s) ignorados de otra placa: ");
      Serial.println(m);
      paquetes_ajenos = 0;
    }
    startTime2 = millis();
  }
}
