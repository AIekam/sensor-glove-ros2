// rekawica_mpu.ino
// ESP32 DevKit V1 + MPU-6050 (GY-521)
// Odczyt IMU, filtr komplementarny, wysyłka ramek $t;phi;theta;z przez USB (115200)
//
// Połączenia:
//   GY-521 VCC -> 3V3
//   GY-521 GND -> GND
//   GY-521 SCL -> GPIO22
//   GY-521 SDA -> GPIO21
//   AD0 niepodłączone (albo do GND) -> adres 0x68, INT niepodłączone

#include <Wire.h>

// ---------- Piny i adres ----------
const int PIN_SDA = 21;
const int PIN_SCL = 22;
const uint8_t MPU_ADDR = 0x68;

// ---------- Rejestry MPU-6050 (wg "MPU-6000/6050 Register Map") ----------
const uint8_t REG_CONFIG       = 0x1A;  // wbudowany filtr dolnoprzepustowy (DLPF)
const uint8_t REG_GYRO_CONFIG  = 0x1B;  // zakres żyroskopu
const uint8_t REG_ACCEL_CONFIG = 0x1C;  // zakres akcelerometru
const uint8_t REG_ACCEL_XOUT_H = 0x3B;  // od tego adresu leży 14 bajtów danych
const uint8_t REG_PWR_MGMT_1   = 0x6B;  // zasilanie / wybudzenie
const uint8_t REG_WHO_AM_I     = 0x75;  // identyfikator układu

// ---------- Przeliczniki dla wybranych zakresów ----------
const float ACC_LSB_NA_G     = 16384.0;  // zakres ±2 g
const float GYRO_LSB_NA_STOPIEN = 131.0; // zakres ±250 °/s

// ---------- Parametry ----------
const uint32_t OKRES_US     = 10000;  // 10 ms -> 100 ramek na sekundę
const float    ALFA         = 0.98;   // waga żyroskopu w filtrze komplementarnym
const int      N_KALIBRACJA = 400;    // próbek do kalibracji (ok. 2 s)

// Znaki kątów. Zależą od tego, jak MPU zostanie przyczepione do dłoni.
// Jeśli "palce w dół" daje ujemne theta, zmień ZNAK_THETA na -1.
const float ZNAK_PHI   = 1.0;
const float ZNAK_THETA = 1.0;

// 1 = wypisuje dane w formacie dla Serial Plottera (do sprawdzania filtru)
// 0 = wypisuje ramki $t;phi;theta;z dla ROS 2
#define TRYB_PLOTTER 0

// ---------- Zmienne globalne ----------
struct Surowe {
  int16_t ax, ay, az;  // akcelerometr
  int16_t gx, gy, gz;  // żyroskop
};

float gx0 = 0, gy0 = 0;        // offset żyroskopu (odczyt w spoczynku)
float phi0 = 0, theta0 = 0;    // kąty w chwili kalibracji = pozycja zerowa
float phi = 0, theta = 0;      // aktualne kąty z filtru [°]
uint32_t ostatniCzas = 0;      // czas poprzedniego cyklu [us]

// ---------- I2C: zapis i odczyt rejestrów ----------
void zapiszRejestr(uint8_t reg, uint8_t wartosc) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);       // który rejestr
  Wire.write(wartosc);   // co do niego wpisać
  Wire.endTransmission();
}

uint8_t czytajRejestr(uint8_t reg) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);                 // ustaw wskaźnik rejestru
  Wire.endTransmission(false);     // false = bez STOP, od razu czytamy
  Wire.requestFrom(MPU_ADDR, (uint8_t)1);
  return Wire.read();
}

// Składa dwa kolejne bajty (starszy, młodszy) w liczbę 16-bitową ze znakiem.
// Dwa osobne odczyty, bo w C++ kolejność wywołań w jednym wyrażeniu nie jest ustalona.
int16_t czytaj16() {
  uint8_t h = Wire.read();
  uint8_t l = Wire.read();
  return (int16_t)((h << 8) | l);
}

// Czyta wszystkie pomiary jednym ciągiem (14 bajtów od 0x3B):
// ACCEL X,Y,Z | TEMP | GYRO X,Y,Z
bool czytajMPU(Surowe &d) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(REG_ACCEL_XOUT_H);
  Wire.endTransmission(false);
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)14) != 14) return false;

  d.ax = czytaj16();
  d.ay = czytaj16();
  d.az = czytaj16();
  czytaj16();          // temperatura - pomijamy
  d.gx = czytaj16();
  d.gy = czytaj16();
  d.gz = czytaj16();
  return true;
}

// ---------- Kąty z samego akcelerometru ----------
// Gdy dłoń się nie rusza, akcelerometr mierzy tylko grawitację,
// więc z kierunku wektora (ax, ay, az) da się policzyć nachylenie.
// Skala nie ma znaczenia (atan2 bierze stosunek), więc liczymy na surowych wartościach.
void katyZAkcelerometru(const Surowe &d, float &phiA, float &thetaA) {
  float ax = d.ax, ay = d.ay, az = d.az;
  phiA   = atan2(ay, az) * RAD_TO_DEG;                    // przechylenie (wokół osi X)
  thetaA = atan2(-ax, sqrt(ay * ay + az * az)) * RAD_TO_DEG; // pochylenie (wokół osi Y)
}

// ---------- Kalibracja ----------
// Dłoń płasko i nieruchomo: średnia z żyroskopu = offset,
// średnie kąty z akcelerometru = pozycja zerowa.
void kalibruj() {
  Serial.println("# Kalibracja: trzymaj MPU plasko i nieruchomo...");
  double sgx = 0, sgy = 0, sphi = 0, stheta = 0;
  int ok = 0;

  for (int i = 0; i < N_KALIBRACJA; i++) {
    Surowe d;
    if (czytajMPU(d)) {
      float phiA, thetaA;
      katyZAkcelerometru(d, phiA, thetaA);
      sgx += d.gx;
      sgy += d.gy;
      sphi += phiA;
      stheta += thetaA;
      ok++;
    }
    delay(5);
  }

  if (ok == 0) {
    Serial.println("# Kalibracja nieudana - brak odczytow z MPU");
    while (true) delay(1000);
  }

  gx0 = sgx / ok;
  gy0 = sgy / ok;
  phi0 = sphi / ok;
  theta0 = stheta / ok;

  // filtr startuje od pozycji zerowej, a nie od 0, żeby nie "dojeżdżał" przez pierwsze sekundy
  phi = phi0;
  theta = theta0;

  Serial.printf("# Offset zyroskopu: gx0=%.1f gy0=%.1f (surowe)\n", gx0, gy0);
  Serial.printf("# Pozycja zerowa: phi0=%.1f theta0=%.1f [st]\n", phi0, theta0);
}

// ---------- setup ----------
void setup() {
  Serial.begin(115200);
  delay(1700);

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);  // 400 kHz (fast mode)

  // Czy coś odpowiada pod adresem 0x68?
  Wire.beginTransmission(MPU_ADDR);
  if (Wire.endTransmission() != 0) {
    Serial.println("# Brak MPU pod adresem 0x68 - sprawdz polaczenia");
    while (true) delay(1000);
  }
  Serial.printf("# WHO_AM_I = 0x%02X (oryginalny MPU-6050 zwraca 0x68)\n",
                czytajRejestr(REG_WHO_AM_I));

  zapiszRejestr(REG_PWR_MGMT_1, 0x01);   // wybudzenie (po włączeniu MPU śpi) + zegar z żyroskopu X
  delay(100);
  zapiszRejestr(REG_CONFIG, 0x03);       // DLPF ok. 44 Hz - mniej szumu, opóźnienie ok. 5 ms
  zapiszRejestr(REG_GYRO_CONFIG, 0x00);  // ±250 °/s
  zapiszRejestr(REG_ACCEL_CONFIG, 0x00); // ±2 g
  delay(100);

  kalibruj();
  ostatniCzas = micros();
}

// ---------- loop ----------
void loop() {
  uint32_t teraz = micros();
  if (teraz - ostatniCzas < OKRES_US) return;   // czekamy na kolejne 10 ms
  float dt = (teraz - ostatniCzas) * 1e-6;      // rzeczywisty czas cyklu [s]
  ostatniCzas = teraz;

  Surowe d;
  if (!czytajMPU(d)) {
    Serial.println("# Blad odczytu MPU");
    return;
  }

  // 1. Kąty z akcelerometru (dokładne w spoczynku, szumią przy ruchu)
  float phiA, thetaA;
  katyZAkcelerometru(d, phiA, thetaA);

  // 2. Prędkości kątowe z żyroskopu [°/s] po odjęciu offsetu
  float wx = (d.gx - gx0) / GYRO_LSB_NA_STOPIEN;
  float wy = (d.gy - gy0) / GYRO_LSB_NA_STOPIEN;

  // 3. Filtr komplementarny:
  //    krótkoterminowo ufamy żyroskopowi (całkowanie: kąt += prędkość * dt),
  //    długoterminowo akcelerometrowi (powoli ściąga dryf).
  phi   = ALFA * (phi   + wx * dt) + (1 - ALFA) * phiA;
  theta = ALFA * (theta + wy * dt) + (1 - ALFA) * thetaA;

  // 4. Względem pozycji zerowej, ze znakami, przycięte do zakresu z formatu ramki
  float phiOut   = constrain(ZNAK_PHI   * (phi   - phi0),   -90.0f, 90.0f);
  float thetaOut = constrain(ZNAK_THETA * (theta - theta0), -90.0f, 90.0f);

  float z = 0.0;  // czujnik zgięcia jeszcze niepodłączony

#if TRYB_PLOTTER
  // filtr vs sam akcelerometr - widać, co robi filtr
  Serial.printf("phi:%.1f,phi_acc:%.1f,theta:%.1f,theta_acc:%.1f\n",
                phiOut, ZNAK_PHI * (phiA - phi0),
                thetaOut, ZNAK_THETA * (thetaA - theta0));
#else
  // 5. Ramka dla ROS 2: $t;phi;theta;z
  Serial.printf("$%lu;%.1f;%.1f;%.2f\n", (unsigned long)millis(), phiOut, thetaOut, z);
#endif
}
