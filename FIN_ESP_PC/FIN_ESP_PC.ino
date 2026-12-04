//// Mario Aguilera Ruiz
//// CICESE 2024

////Code for ESP32 board connected to the PC
//// Corregido para ESP32 Arduino core 3.x

#include <esp_now.h>
#include <WiFi.h>

int16_t roll, pitch, yaw, arm, thr, rolld, pitchd, p_roll, i_roll, d_roll, yawd;
float roll2, pitch2;   // grados con decimales

// ============================================================
//  >>> AQUI VA LA MAC DE LA ESP32 DEL DRON (la que recibe) <<<
//  Formato: cada par de la MAC se escribe como 0x..
//  Ejemplo: si la MAC es 04:B2:47:83:0C:D4
//  queda:   {0x04, 0xB2, 0x47, 0x83, 0x0C, 0xD4}
// ============================================================
uint8_t esp32_dron_mac[] = {0x04, 0xB2, 0x47, 0x83, 0x0C, 0xD4};

unsigned long lastTime = 0, sampleTime = 100;

// Failsafe del lado PC: si la interfaz deja de mandar lineas (se cerro, se colgo o se
// desconecto el USB) en PC_TIMEOUT_MS, se manda arm=0 y throttle=0 al dron.
#define PC_TIMEOUT_MS 1000
unsigned long t_ultima_linea = 0;
bool hubo_linea = false;

// Paquetes que llegan de una placa que NO es la del dron (se ignoran)
volatile uint32_t paquetes_ajenos = 0;
uint8_t mac_ajena[6];
unsigned long t_aviso = 0;

//structure for ESP-NOW message
struct esp_now_msg {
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

//function to initialize ESP-NOW protocol
void InitESPNow() {
  if (esp_now_init() == ESP_OK) {
    Serial.println("ESPNow Init Success");
  } else {
    Serial.println("ESPNow Init Failed");
    ESP.restart();
  }
}

//function to send ESP-NOW protocol
void enviar(esp_now_msg msg) {
  esp_err_t result = esp_now_send(esp32_dron_mac, (uint8_t *)&msg, sizeof(msg));
}

//callback function to receive ESP-NOW messages
//(firma nueva del core 3.x: recibe esp_now_recv_info_t en lugar de la MAC)
//Solo se aceptan datos de la ESP del dron: si otra placa transmite, se ignora y se avisa.
//Linea que se manda a la PC:
//  roll,pitch,yaw,estado,thr,roll_d,pitch_d,yaw_d,P,I,D
//  - roll/pitch en grados (1 decimal), yaw en grados
//  - estado: bits (ver FIN_ESP_DRON.ino): 1 armado, 2 enlace OK, 4 PID leidos,
//            8 PID de la interfaz, 16 re-armado bloqueado, 128 firmware con eco
//  - thr..D: lo que el dron esta aplicando de verdad (eco)
void OnDataRecv(const esp_now_recv_info_t *info, const uint8_t *datas, int data_len) {
  if (data_len < (int)sizeof(esp_now_msg)) return;  // ignora paquetes incompletos
  if (memcmp(info->src_addr, esp32_dron_mac, 6) != 0) {
    memcpy(mac_ajena, info->src_addr, 6);
    paquetes_ajenos++;
    return;
  }

  esp_now_msg m;
  memcpy(&m, datas, sizeof(m));

  char linea[96];
  snprintf(linea, sizeof(linea), "%.1f,%.1f,%d,%d,%d,%d,%d,%d,%d,%d,%d",
           m.roll / 10.0, m.pitch / 10.0, m.yaw, m.arm, m.thr, m.rolld, m.pitchd, m.yawd,
           m.p_roll, m.i_roll, m.d_roll);
  Serial.println(linea);
}

void setup() {
  Serial.begin(115200);

  //Setup ESP-NOW
  WiFi.mode(WIFI_STA);
  InitESPNow();

  esp_now_peer_info_t peer;
  memset(&peer, 0, sizeof(peer));   // inicializa toda la estructura en cero
  peer.channel = 0;                 // 0 = usa el canal actual del WiFi
  peer.encrypt = false;
  memcpy(peer.peer_addr, esp32_dron_mac, 6);

  if (esp_now_add_peer(&peer) != ESP_OK) {
    Serial.println("Error al agregar el peer (revisa la MAC)");
  }
  Serial.print("MAC de esta placa (ESP de la PC): ");
  Serial.println(WiFi.macAddress());   // debe coincidir con esp32_pc_mac[] de FIN_ESP_DRON.ino

  esp_now_register_recv_cb(OnDataRecv);
}

void loop() {
  //Read data from PC
  if (Serial.available() > 0) {
    String input = Serial.readStringUntil('\n');
    input.trim();
    int index1 = input.indexOf(',');
    int index2 = input.indexOf(',', index1 + 1);
    int index3 = input.indexOf(',', index2 + 1);
    int index4 = input.indexOf(',', index3 + 1);
    int index5 = input.indexOf(',', index4 + 1);
    int index6 = input.indexOf(',', index5 + 1);
    if (index1 != -1 && index2 != -1 && index3 != -1 && index4 != -1 && index5 != -1 && index6 != -1) {
      arm    = input.substring(0, index1).toInt();
      thr    = input.substring(index1 + 1, index2).toInt();
      rolld  = input.substring(index2 + 1, index3).toInt();
      pitchd = input.substring(index3 + 1, index4).toInt();
      p_roll = input.substring(index4 + 1, index5).toInt();
      i_roll = input.substring(index5 + 1, index6).toInt();
      int index7 = input.indexOf(',', index6 + 1);   // campo opcional: yaw_cmd
      if (index7 != -1) {
        d_roll = input.substring(index6 + 1, index7).toInt();
        yawd   = input.substring(index7 + 1).toInt();
      } else {
        d_roll = input.substring(index6 + 1).toInt();
        yawd   = 0;
      }
      t_ultima_linea = millis();
      hubo_linea = true;
    }
  }

  //Failsafe del lado PC: sin lineas de la interfaz -> desarmar y throttle a 0
  if (!hubo_linea || millis() - t_ultima_linea > PC_TIMEOUT_MS) {
    arm = 0;
    thr = 0;
    rolld = 0;
    pitchd = 0;
    yawd = 0;
  }

  //Aviso (1 vez por segundo) si llegan paquetes de otra placa que no es el dron
  if (paquetes_ajenos > 0 && millis() - t_aviso > 1000) {
    char m[96];
    snprintf(m, sizeof(m), "AVISO: %lu paquete(s) ignorados de otra placa %02X:%02X:%02X:%02X:%02X:%02X",
             (unsigned long)paquetes_ajenos, mac_ajena[0], mac_ajena[1], mac_ajena[2],
             mac_ajena[3], mac_ajena[4], mac_ajena[5]);
    Serial.println(m);
    paquetes_ajenos = 0;
    t_aviso = millis();
  }

  //send data to the quadcopter every 100ms
  if (millis() - lastTime > sampleTime) {
    lastTime = millis();
    esp_now_msg msg;
    memset(&msg, 0, sizeof(msg));
    msg.arm = arm;
    msg.thr = thr;
    msg.rolld = rolld;
    msg.pitchd = pitchd;
    msg.p_roll = p_roll;
    msg.i_roll = i_roll;
    msg.d_roll = d_roll;
    msg.yawd = yawd;

    enviar(msg);
  }
}
