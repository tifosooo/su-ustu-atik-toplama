/* ============================================================================
   arac_mega.ino
   Su üstü atık toplama aracı, Arduino Mega 2560 programı (rapor, Bölüm 7.3)

   Program ne yapıyor?
     1) Raspberry Pi'den saniyede 20 kez itki komutu alıyor, iki ESC'ye darbe olarak yazıyor.
     2) Yönü (BNO055), duvara uzaklığı (3 ultrasonik) ve gerilimleri okuyup Pi'ye gönderiyor.
     3) Komut kesilirse, butona basılırsa ya da batarya biterse iticileri durduruyor.

   Nasıl denenir?
     SIMULASYON 1 iken sensör, kumanda ve Raspberry Pi gerekmez. Program sahte girişler
     üretir ve ne yaptığını yazar. Kartı USB'ye takıp ya da wokwi.com'da boş bir Arduino Mega
     projesine yapıştırıp Seri Monitör'ü 115200'de açın. Bu kipte ESC ve röle bacaklarına
     hiçbir şey yazılmaz. Araca yüklerken SIMULASYON 0 yapılacak.

   Kart: Arduino Mega 2560. Servo ve Wire dışında kütüphane gerekmiyor, ikisi de Arduino IDE ile geliyor.
   Program henüz araçta denenmedi. Yanında ÖLÇ yazan sabitler tezgâh testinden sonra değişecek.
   ============================================================================ */

#include <Servo.h>
#include <Wire.h>
#include <avr/wdt.h>

#define SIMULASYON 1                       // 1: bilgisayarda deneme, 0: araca yüklerken

// ------------------------------------------------------------------ Bacaklar
const byte ESC_SOL_BACAK = 9;
const byte ESC_SAG_BACAK = 10;
const byte ROLE_BACAK    = 7;              // K1'in MOSFET'i, 10 kΩ ile toprağa çekili (LOW = iticiler enerjisiz)
const byte BUTON_BACAK   = 4;              // mantar butonun NO kontağı, basılınca toprağa bağlanır
const byte TETIK[3]      = {22, 24, 26};   // ultrasonik sensörler: ön, sol, sağ
const byte YANKI[3]      = {2, 3, 18};     // kesme alabilen bacaklar
const byte GERILIM[3]    = {A0, A1, A2};   // batarya A, batarya B, röle çıkışı (Şekil 3.5'teki VA, VB, VK)
// Kumanda alıcısının "iBUS SERVO" çıkışı 17'ye (RX2), Raspberry Pi USB'ye bağlanır.
// BNO055: SDA 20, SCL 21. Sensör 3,3 V ile çalışıyor, Mega'nın bu iki hattı ise 5 V'a çekili.
// Modülün üstünde seviye çevirici yoksa araya bir tane konmalı, yoksa sensör zarar görebilir.

// ------------------------------------------------------------------ Sabitler
// İtki (Bölüm 3.2)
const float T_TAM   = 20.6;                // N, tam gazda ileri itki (satıcı). ÖLÇ
const float T_MAKS  = 14.7;                // N, bir iticinin üst sınırı, 15 A'e karşılık gelir. ÖLÇ
const float K_TERS  = 0.30;                // ters itki en çok T_MAKS'ın bu kadarı (denklem 7.13)
const float GERI    = 0.79;                // aynı gazda geri itki / ileri itki (T200 iticisinin verisinden). ÖLÇ
const float T_ELLE  = 5.0;                 // N, kumanda çubuğu sonundayken itki
const int   NOTR    = 1500;                // µs, itici duruyor
const int   TAM_GAZ = 500;                 // µs, nötr ile tam gaz arası. ÖLÇ
const int   OLU_BOLGE = 0;                 // µs, nötrün iki yanında pervanenin dönmediği kısım. ÖLÇ
const int   ADIM    = 20;                  // µs, darbe 20 ms'de en çok bu kadar değişir

// Süreler, ms (Bölüm 3.6.2)
const unsigned long KOMUT_SURESI = 500;    // bu süre komut gelmezse iticiler nötr
const unsigned long KESIK_SURESI = 1500;   // nötrde en çok bu kadar beklenir (toplam 2 s), sonra başlatma elle
const unsigned long ESC_ACILIS   = 3000;   // röle çekince ESC'ler önce bu süre nötr görmeli

// Gerilimler, V (Bölüm 3.6.3)
const float DONUS_V  = 14.4;               // 5 s altında kalırsa Pi'ye "dön" uyarısı
const float KRITIK_V = 13.6;               // 2 s altında kalırsa iticiler durur
const float FARK_V   = 1.0;                // iki batarya arasında izin verilen fark
const float ROLE_V   = 5.0;                // röle çıkışı bunun altındaysa kontak açık demektir
const float BOLUCU   = (10.0 + 1.5) / 1.5; // 10 kΩ ve 1,5 kΩ'luk gerilim bölücü
const float DUZELTME[3] = {1.000, 1.000, 1.000};   // multimetreyle karşılaştırılacak. ÖLÇ

// ------------------------------------------------------------------ Durum
enum { BEKLE, HAZIRLA, CALIS, KESIK };
//  BEKLE   : röle açık, iticiler nötr, elle başlatma bekleniyor
//  HAZIRLA : röle çekili, ESC'ler açılırken 3 s nötr bekleniyor
//  CALIS   : komutlar iticilere yazılıyor
//  KESIK   : komut kesildi, iticiler nötr, röle hâlâ çekili

enum { ILK_ACILIS, BUTONA_BASILDI, KUMANDADAN, PI_DURDURDU,           // araç en son neden durdu?
       BATARYA_BITTI, ROLE_CEKMEDI, BAGLANTI_KOPTU, IMU_ARIZASI };

struct Hat { unsigned long son; byte ardisik; };   // bir hattın son mesaj zamanı ve üst üste gelen mesaj sayısı

byte durum = BEKLE;
byte neden = ILK_ACILIS;
bool role  = false;                        // true = röle çekili, iticilerde enerji var
bool elle  = false;                        // true = araç kumandayla sürülüyor
int  darbeSol = NOTR, darbeSag = NOTR;
unsigned long simdi = 0, durumZamani = 0, roleZamani = 0;
Hat  piHat = {0, 0}, kumandaHat = {0, 0};
Servo escSol, escSag;

// ------------------------------------------------------------------ Küçük yardımcılar
byte crc8(const byte *d, byte n) {         // mesajın bozulup bozulmadığını anlamak için
  byte c = 0;
  while (n--) {
    c ^= *d++;
    for (byte i = 0; i < 8; i++) c = (c & 0x80) ? (c << 1) ^ 0x07 : (c << 1);
  }
  return c;
}

// Koşul aralıksız olarak "sure" kadar doğru kaldıysa true döner.
bool surekli(bool kosul, unsigned long &bas, unsigned long sure) {
  if (!kosul) bas = simdi;
  return kosul && simdi - bas >= sure;
}

void mesajGeldi(Hat &h) {                  // hattan düzgün bir mesaj gelince çağrılır
  if (simdi - h.son > KOMUT_SURESI) h.ardisik = 0;                        // kesintiden sonra baştan say
  if (h.ardisik < 3) h.ardisik++;
  h.son = simdi;
}
bool hatVar(Hat &h) { return h.ardisik >= 3 && simdi - h.son <= KOMUT_SURESI; }

// İstenen itkiyi (N) ESC darbesine (µs) çevirir. İtki gazın karesiyle artıyor kabul edildi.
int darbeBul(float T) {
  T = constrain(T, -K_TERS * T_MAKS, T_MAKS);
  if (fabs(T) < 0.05) return NOTR;
  float gaz = sqrt(T > 0 ? T / T_TAM : -T / (GERI * T_TAM));        // 0 ile 1 arası
  int   fark = OLU_BOLGE + (TAM_GAZ - OLU_BOLGE) * gaz + 0.5;
  return T > 0 ? NOTR + fark : NOTR - fark;
}

// ------------------------------------------------------------------ Raspberry Pi'den gelen komut
// 10 bayt: 0xAA 0x55 | tür = 1 | sıra | sol itki | sağ itki | bayrak | CRC-8
//   itkiler int16, birimi 0,01 N.   bayrak: bit 0 = görev hazır,
//   bit 1 = durdur (görev bitti ya da yer istasyonundan acil stop geldi)
// Pi seri hattı açtığında Mega yeniden başlar. Pi programı hattı görevden önce bir kez açmalı,
// görev sırasında kapatıp açmamalı.
byte  piTampon[10], piSayac = 0;
int   sonSira = -1;
float piSol = 0, piSag = 0;
bool  piHazir = false, piDurdur = false;

void piBayti(byte b) {
  if (piSayac == 0 && b != 0xAA) return;
  if (piSayac == 1 && b != 0x55) { piSayac = (b == 0xAA); return; }
  piTampon[piSayac++] = b;
  if (piSayac < 10) return;
  piSayac = 0;
  if (piTampon[2] != 1 || crc8(piTampon + 2, 7) != piTampon[9]) return;   // mesaj bozuk
  if (piTampon[3] == sonSira) return;                                     // aynı mesaj yineleniyor
  sonSira = piTampon[3];
  mesajGeldi(piHat);
  piSol    = (int)word(piTampon[5], piTampon[4]) / 100.0;
  piSag    = (int)word(piTampon[7], piTampon[6]) / 100.0;
  piHazir  = piTampon[8] & 1;
  piDurdur = piTampon[8] & 2;
}

// ------------------------------------------------------------------ Kumanda alıcısı (iBUS)
// 32 bayt: 0x20 0x40 | 14 kanal (1000–2000) | toplam.  Kullandığımız kanallar:
//   1 yön çubuğu, 2 ileri-geri çubuğu, 5 başlat/durdur anahtarı, 6 otonom/elle anahtarı
// 5. kanal üç konumlu anahtara (SWC) atanacak: bir uç durdur, öbür uç başlat. Ortası yalnız
// failsafe için, vericide failsafe kaydedilirken anahtar ortada tutulacak. Verici kapanınca
// alıcı ya bu orta değeri gönderiyor ya da değerleri 1000–2000 aralığının dışına çıkarıyor,
// program ikisini de "kumanda yok" sayıyor. Alıcı son değeri tutmaya devam ederse kopma
// anlaşılamaz, bu yüzden pervaneler takılmadan denenmeli.
byte ibTampon[32], ibSayac = 0;
int  kanal[6] = {1500, 1500, 1000, 1500, 1000, 1000};

void kumandaBayti(byte b) {
  if (ibSayac == 0 && b != 0x20) return;
  if (ibSayac == 1 && b != 0x40) { ibSayac = (b == 0x20); return; }
  ibTampon[ibSayac++] = b;
  if (ibSayac < 32) return;
  ibSayac = 0;
  unsigned int toplam = 0xFFFF;
  for (byte i = 0; i < 30; i++) toplam -= ibTampon[i];
  if (toplam != word(ibTampon[31], ibTampon[30])) return;
  for (byte i = 0; i < 6; i++) {
    unsigned int k = word(ibTampon[3 + 2 * i], ibTampon[2 + 2 * i]);
    if (k < 900 || k > 2100) return;                                      // verici kapalı
    if (i == 4 && k > 1300 && k < 1700) return;                           // failsafe değeri
  }
  for (byte i = 0; i < 6; i++) kanal[i] = word(ibTampon[3 + 2 * i], ibTampon[2 + 2 * i]);
  mesajGeldi(kumandaHat);
}

float cubuk(int k) {                       // -1 ile +1 arası, ortada küçük bir ölü bölge var
  return abs(k - 1500) < 30 ? 0 : constrain((k - 1500) / 500.0, -1.0, 1.0);
}

// ------------------------------------------------------------------ Simülasyon girişleri
#if SIMULASYON
float simVolt[2] = {16.0, 15.9};           // batarya A ve B
bool  simButon = false;
#endif

// ------------------------------------------------------------------ Sensörler
const byte BNO = 0x28;
float yon = 0;                             // derece, sağa dönünce artar
byte  imuHata = 0, imuKalibre = 0;
bool  imuTamam = false;                    // sensör cevap veriyor ve görev sırasında kendini sıfırlamadı

bool imuYaz(byte yazmac, byte deger) {
  Wire.beginTransmission(BNO);
  Wire.write(yazmac);
  Wire.write(deger);
  return Wire.endTransmission() == 0;
}

bool imuOku(byte yazmac, byte *d, byte n) {
  Wire.beginTransmission(BNO);
  Wire.write(yazmac);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(BNO, n) != n) return false;
  while (n--) *d++ = Wire.read();
  return true;
}

void yonOku() {
#if SIMULASYON
  imuTamam = true;
#else
  static byte sayac = 0, kipHata = 0;
  byte d[2], kip;
  if (!imuOku(0x1A, d, 2) || !imuOku(0x3D, &kip, 1)) {
    if (imuHata < 10) imuHata++;
    else imuTamam = false;                 // 0,2 s'dir cevap yok
  } else if ((kip & 0x0F) != 0x08) {
    if (++kipHata >= 2) {                  // tek bir hatalı okuma sayılmaz
      imuYaz(0x3D, 0x08);                  // sensör kendini sıfırlamış, yönü baştan saymaya başlayacak
      imuTamam = false;
    }
  } else {
    yon = word(d[1], d[0]) / 16.0;
    imuHata = kipHata = 0;
    if (durum == BEKLE) imuTamam = true;   // arızadan sonra ancak araç dururken yeniden güvenilir
  }
  if (++sayac >= 50) { sayac = 0; imuOku(0x35, &imuKalibre, 1); }         // kalibrasyon durumu, saniyede bir
#endif
}

float volt[3] = {0, 0, 0};                 // batarya A, batarya B, röle çıkışı
bool  dusuk = false, kritik = false, fark = false, yapisik = false;

float hamGerilim(byte i) {
#if SIMULASYON
  return i < 2 ? simVolt[i] : (role ? max(simVolt[0], simVolt[1]) : 0);
#else
  return analogRead(GERILIM[i]) * 2.56 / 1024 * BOLUCU * DUZELTME[i];
#endif
}

float bara() { return max(volt[0], volt[1]); }   // ideal diyotlar yüksek olanı baraya verir

void gerilimOku() {
  static unsigned long t1 = 0, t2 = 0, t3 = 0, t4 = 0;
  volt[0] += 0.02 * (hamGerilim(0) - volt[0]);   // yaklaşık 1 s'lik süzgeç
  volt[1] += 0.02 * (hamGerilim(1) - volt[1]);
  volt[2]  = hamGerilim(2);
  dusuk    = surekli(bara() < DONUS_V, t1, 5000);
  kritik   = surekli(bara() < KRITIK_V, t2, 2000);
  fark     = surekli(fabs(volt[0] - volt[1]) > FARK_V, t3, 5000);
  yapisik  = surekli(!role && volt[2] > ROLE_V, t4, 10000);
}

unsigned int mesafe[3] = {0, 0, 0};        // mm.  0 = yankı yok, 250 = duvar 25 cm'de ya da daha yakında
volatile unsigned long yankiBasi[3], yankiSuresi[3];

void yankiDegisti(byte i) {                // yankı bacağı değişince çalışır
  if (digitalRead(YANKI[i])) yankiBasi[i] = micros();
  else yankiSuresi[i] = micros() - yankiBasi[i];
}
void yanki0() { yankiDegisti(0); }
void yanki1() { yankiDegisti(1); }
void yanki2() { yankiDegisti(2); }

void mesafeOku() {                         // 50 ms'de bir, sensörler sırayla ateşlenir
#if !SIMULASYON
  static byte i = 0;
  static unsigned int eski[3][2];
  noInterrupts();
  unsigned long sure = yankiSuresi[i];
  yankiSuresi[i] = 0;
  interrupts();
  unsigned long mm = sure * 0.1715;        // ses 343 m/s, yol gidiş ve dönüş
  if (mm > 4500) mm = 0;
  else if (mm > 0 && mm < 250) mm = 250;   // sensör 25 cm'den yakını ölçemiyor
  unsigned int a = eski[i][0], b = eski[i][1];
  mesafe[i] = max(min(a, b), min(max(a, b), mm));   // son üç ölçümün ortancası
  eski[i][1] = a;
  eski[i][0] = mm;
  i = (i + 1) % 3;
  digitalWrite(TETIK[i], HIGH);
  delayMicroseconds(20);
  digitalWrite(TETIK[i], LOW);
#endif
}

bool butonBasili() {                       // iki okumada da basılıysa basılı say (sıçramaya karşı)
  static byte sayac = 0;
#if SIMULASYON
  bool b = simButon;
#else
  bool b = digitalRead(BUTON_BACAK) == LOW;
#endif
  if (!b) sayac = 0;
  else if (sayac < 2) sayac++;
  return sayac >= 2;
}

// ------------------------------------------------------------------ Güvenlik (saniyede 50 kez)
void roleYaz(bool cek) {
  if (cek != role) roleZamani = simdi;
  role = cek;
#if !SIMULASYON
  digitalWrite(ROLE_BACAK, cek);
#endif
}

void gec(byte yeni) { durum = yeni; durumZamani = simdi; }

void dur(byte n) { neden = n; gec(BEKLE); }

void guvenlik() {
  static bool oncekiAnahtar = true;        // açılışta anahtar "başlat"taysa önce "durdur"a alınmalı
  static bool oncekiElle    = false;
  bool anahtar    = kanal[4] > 1700;       // başlat/durdur
  elle            = kanal[5] > 1700;       // otonom/elle
  bool buton      = butonBasili();
  bool kumandaVar = hatVar(kumandaHat);
  bool piVar      = hatVar(piHat);
  bool komutVar   = kumandaVar && (elle || piVar);

  // Beklemeden durduran nedenler. Elle sürüşte Pi'ye ve BNO055'e bakılmıyor, elle sürüşten
  // otonoma geçilince de araç önce duruyor.
  if (durum != BEKLE) {
    if (buton)                                                          dur(BUTONA_BASILDI);
    else if (kumandaVar && !anahtar)                                    dur(KUMANDADAN);
    else if (oncekiElle && !elle)                                       dur(KUMANDADAN);
    else if (!elle && piVar && piDurdur)                                dur(PI_DURDURDU);
    else if (!elle && !imuTamam)                                        dur(IMU_ARIZASI);
    else if (kritik)                                                    dur(BATARYA_BITTI);
    else if (role && simdi - roleZamani > 500 && volt[2] < ROLE_V)      dur(ROLE_CEKMEDI);
  }

  // Başlatma: anahtar "durdur"dan "başlat"a getirildiği anda koşullar da uygun olmalı.
  // Röle açıldıktan sonra kondansatörler boşalana kadar (VK < 5 V) yeniden başlatılamaz.
  bool otonomHazir = piVar && piHazir && !piDurdur && imuTamam && bara() >= DONUS_V;
  bool elleHazir   = cubuk(kanal[0]) == 0 && cubuk(kanal[1]) == 0 && bara() >= KRITIK_V;
  bool baslat      = kumandaVar && anahtar && !oncekiAnahtar && !buton && volt[2] < ROLE_V
                     && (elle ? elleHazir : otonomHazir);

  switch (durum) {
    case BEKLE:
      if (baslat) gec(HAZIRLA);
      break;
    case HAZIRLA:
      if (!komutVar) dur(BAGLANTI_KOPTU);
      else if (simdi - durumZamani >= ESC_ACILIS) gec(CALIS);
      break;
    case CALIS:
      if (!komutVar) gec(KESIK);
      break;
    case KESIK:
      if (komutVar) gec(CALIS);
      else if (simdi - durumZamani >= KESIK_SURESI) dur(BAGLANTI_KOPTU);
      break;
  }
  if (kumandaVar) oncekiAnahtar = anahtar;
  oncekiElle = elle;

  // Röle: durunca ESC'ler önce nötr komutunu görsün diye 100 ms sonra açılır
  if (durum != BEKLE) roleYaz(true);
  else if (simdi - durumZamani >= 100) roleYaz(false);
}

// ------------------------------------------------------------------ İticilere yazma (saniyede 50 kez)
void itkiYaz() {
  if (durum != CALIS) {
    darbeSol = darbeSag = NOTR;            // dururken yavaşlatma yok, doğrudan nötr
  } else {
    float sol = piSol, sag = piSag;
    if (elle) {                            // elle sürüşte kumanda çubukları geçerli
      sol = T_ELLE * (cubuk(kanal[1]) + cubuk(kanal[0]));
      sag = T_ELLE * (cubuk(kanal[1]) - cubuk(kanal[0]));
    }
    darbeSol += constrain(darbeBul(sol) - darbeSol, -ADIM, ADIM);
    darbeSag += constrain(darbeBul(sag) - darbeSag, -ADIM, ADIM);
  }
#if !SIMULASYON
  escSol.writeMicroseconds(darbeSol);
  escSag.writeMicroseconds(darbeSag);
#endif
}

// ------------------------------------------------------------------ Pi'ye giden bilgi (saniyede 50 kez)
// 23 bayt: 0xAA 0x55 | tür = 2 | son sıra | yön (0,01°) | kalibrasyon | 3 mesafe (mm) |
//          3 gerilim (mV) | durum | neden | uyarı | CRC-8.   İki baytlık sayılarda önce küçük bayt gelir.
//   durum ve neden yukarıdaki enum'ların sıra numarasıdır (0'dan başlar).
//   uyarı bitleri: 0 batarya düşük, 1 bataryalar farklı, 2 batarya bitti, 3 röle kontağı yapışmış,
//                  4 BNO055 arızalı, 5 röle çekili, 6 elle sürüş
void bilgiGonder() {
  byte m[23], n = 0;
  unsigned int sayi[7] = {(unsigned int)(yon * 100), mesafe[0], mesafe[1], mesafe[2],
                          (unsigned int)(volt[0] * 1000), (unsigned int)(volt[1] * 1000),
                          (unsigned int)(volt[2] * 1000)};
  m[n++] = 0xAA;  m[n++] = 0x55;  m[n++] = 2;  m[n++] = sonSira;
  m[n++] = lowByte(sayi[0]);  m[n++] = highByte(sayi[0]);  m[n++] = imuKalibre;
  for (byte i = 1; i < 7; i++) { m[n++] = lowByte(sayi[i]);  m[n++] = highByte(sayi[i]); }
  m[n++] = durum;
  m[n++] = neden;
  m[n++] = dusuk | fark << 1 | kritik << 2 | yapisik << 3 | !imuTamam << 4 | role << 5 | elle << 6;
  m[n] = crc8(m + 2, n - 2);
  Serial.write(m, 23);
}

// ------------------------------------------------------------------ Simülasyon senaryosu
#if SIMULASYON
// Komutlar gerçek mesaj biçiminde üretilip yukarıdaki aynı fonksiyonlardan geçiriliyor.
//    2 s     anahtar "başlat"a getirilir, 3 s hazırlık var, 5. saniyede iticiler döner
//   20–21 s  Pi'nin mesajları kesilir: 0,5 s sonra nötr, mesaj gelince devam
//   25–29 s  Pi'nin mesajları kesilir: 2 s'yi geçtiği için röle açılır
//   33 s     anahtar "durdur"dan "başlat"a getirilir, araç yeniden çalışır
//   40–41 s  mantar butona basılır, 46 s'de yeniden başlatılır
//   52–56 s  kumanda kapalıdır, 58 s'de yeniden başlatılır
//   65 s     batarya 14,2 V'a iner: "dön" uyarısı.   75 s: 13,4 V'a iner ve araç durur
bool arada(float t, float a, float b) { return t >= a && t < b; }

void sahteGirisler() {
  static unsigned long tPi = 0, tKum = 0;
  static byte sira = 0;
  float t = simdi / 1000.0;
  simButon = arada(t, 40, 41);
  simVolt[0] = t < 65 ? 16.0 : (t < 75 ? 14.2 : 13.4);
  simVolt[1] = simVolt[0] - 0.1;

  if (simdi - tPi >= 50) {                 // sahte Raspberry Pi, saniyede 20 mesaj
    tPi = simdi;
    if (!arada(t, 20, 21) && !arada(t, 25, 29)) {
      int sol = arada(t, 14, 18) ? 300 : 180;           // 14–18 s arası sağa dönüş
      int sag = arada(t, 14, 18) ? 60 : 180;            // düz gidişte 1,80 N, yani 0,3 m/s
      byte m[10] = {0xAA, 0x55, 1, sira++, lowByte(sol), highByte(sol), lowByte(sag), highByte(sag), 1, 0};
      m[9] = crc8(m + 2, 7);
      if (sira % 40 == 0) m[4] ^= 0x10;                 // ara sıra bozuk mesaj gelsin
      for (byte i = 0; i < 10; i++) piBayti(m[i]);
    }
  }
  if (simdi - tKum >= 20) {                // sahte kumanda alıcısı
    tKum = simdi;
    bool acik = arada(t, 2, 32) || arada(t, 33, 45) || arada(t, 46, 57) || t >= 58;
    unsigned int k[14] = {1500, 1500, 1000, 1500, acik ? 2000u : 1000u, 1000, 1500,
                          1500, 1500, 1500, 1500, 1500, 1500, 1500};
    byte m[32] = {0x20, 0x40};
    unsigned int toplam = 0xFFFF;
    for (byte i = 0; i < 14; i++) {
      if (arada(t, 52, 56)) k[i] |= 0x2000;             // verici kapalıyken alıcının davranışı
      m[2 + 2 * i] = lowByte(k[i]);
      m[3 + 2 * i] = highByte(k[i]);
    }
    for (byte i = 0; i < 30; i++) toplam -= m[i];
    m[30] = lowByte(toplam);
    m[31] = highByte(toplam);
    for (byte i = 0; i < 32; i++) kumandaBayti(m[i]);
  }
}

void ekranaYaz() {                         // durum ya da röle değişince ve saniyede bir yazar
  static byte eski = 255;
  static bool eskiRole = false;
  static unsigned long son = 0;
  if (durum == eski && role == eskiRole && simdi - son < 1000) return;
  const char *ad[]  = {"BEKLE  ", "HAZIRLA", "CALIS  ", "KESIK  "};
  const char *ned[] = {"ilk acilis", "butona basildi", "kumandadan durduruldu", "Pi durdurdu",
                       "batarya bitti", "role cekmedi", "baglanti koptu", "imu arizasi"};
  Serial.print(simdi / 1000.0, 2);
  Serial.print(F(" s  "));
  Serial.print(ad[durum]);
  Serial.print(F("  sol "));
  Serial.print(darbeSol);
  Serial.print(F("  sag "));
  Serial.print(darbeSag);
  Serial.print(role ? F("  role cekili   ") : F("  role birakti  "));
  Serial.print(bara(), 1);
  Serial.print(F(" V"));
  if (durum == BEKLE) { Serial.print(F("  neden: ")); Serial.print(ned[neden]); }
  if (dusuk) Serial.print(F("  UYARI: batarya dusuk, don"));
  Serial.println();
  eski = durum;
  eskiRole = role;
  son = simdi;
}
#endif

// ------------------------------------------------------------------ Kurulum ve döngü
void setup() {
  MCUSR = 0;                               // watchdog'dan dönüldüyse sayacı kapatabilmek için gerekli
  wdt_disable();
  pinMode(LED_BUILTIN, OUTPUT);
  Serial.begin(115200);
#if !SIMULASYON
  digitalWrite(ROLE_BACAK, LOW);           // önce röle açık ve iticiler nötr
  pinMode(ROLE_BACAK, OUTPUT);
  escSol.attach(ESC_SOL_BACAK);
  escSag.attach(ESC_SAG_BACAK);
  escSol.writeMicroseconds(NOTR);
  escSag.writeMicroseconds(NOTR);
  pinMode(BUTON_BACAK, INPUT_PULLUP);
  for (byte i = 0; i < 3; i++) { pinMode(TETIK[i], OUTPUT); pinMode(YANKI[i], INPUT); }
  attachInterrupt(digitalPinToInterrupt(YANKI[0]), yanki0, CHANGE);
  attachInterrupt(digitalPinToInterrupt(YANKI[1]), yanki1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(YANKI[2]), yanki2, CHANGE);
  Serial2.begin(115200);
  analogReference(INTERNAL2V56);
  for (byte i = 0; i < 10; i++) analogRead(GERILIM[0]);   // referans oturana kadar ilk okumalar atılır
  Wire.begin();
#ifdef WIRE_HAS_TIMEOUT
  Wire.setWireTimeout(3000, true);         // hat takılırsa program kilitlenmesin
#endif
  delay(700);                              // BNO055 yaklaşık 0,65 s'de açılıyor
  imuYaz(0x3D, 0x08);                      // IMU kipi: manyetometre kapalı, göreli yön
  delay(20);
#endif
  volt[0] = hamGerilim(0);
  volt[1] = hamGerilim(1);
  // Program 250 ms takılırsa kart kendini yeniden başlatır, bu sırada röle açık kalır.
  // Bazı eski Mega kartlarda önyükleyici watchdog'dan sonra açılamıyor. O durumda da röle
  // açık kaldığı için araç güvende, ama kartın önyükleyicisini yenilemek gerekir.
  wdt_enable(WDTO_250MS);
}

void loop() {
  static unsigned long tDongu = 0, tMesafe = 0;
  simdi = millis();

#if SIMULASYON
  sahteGirisler();
#else
  while (Serial.available())  piBayti(Serial.read());
  while (Serial2.available()) kumandaBayti(Serial2.read());
#endif

  if (simdi - tDongu >= 20) {              // saniyede 50 kez
    tDongu = simdi;
    yonOku();
    gerilimOku();
    guvenlik();
    itkiYaz();
#if SIMULASYON
    ekranaYaz();
#else
    bilgiGonder();
#endif
    digitalWrite(LED_BUILTIN, durum == CALIS || (durum != BEKLE && simdi / 100 % 2) || simdi % 1000 < 50);
  }
  if (simdi - tMesafe >= 50) { tMesafe = simdi; mesafeOku(); }

  wdt_reset();
}
