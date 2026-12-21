/* Nama: Krisna Sanjaya
 * NIM : 24080960001
 * KLS : Robotika
 * Projec-2
 * File:        uascode2.c
 * Description: Project-2 Line Follower e-puck (Webots R2025a) dengan 3 sensor garis.
 *
 * Motor  : "left wheel motor", "right wheel motor"
 * Sensor : "sen_ki" (kiri), "sen_t" (tengah), "sen_ka" (kanan)
 *
 * Aturan perilaku (sesuai tabel soal), L = kiri, C = tengah, R = kanan:
 *   C saja        (010) -> bergerak lurus
 *   L saja        (100) -> koreksi arah ke kiri
 *   R saja        (001) -> koreksi arah ke kanan
 *   L + C         (110) -> belok kiri secara terkendali
 *   C + R         (011) -> belok kanan secara terkendali
 *   tidak ada     (000) -> cari garis ke arah terakhir garis terlihat,
 *                          jika tetap tidak ketemu -> berhenti aman
 *   kombinasi lain (111, 101) -> lurus pelan
 *
 * Kalibrasi otomatis: saat simulasi mulai, robot diam beberapa langkah.
 * Sensor tengah berada di atas garis, sensor kiri/kanan di atas lantai,
 * sehingga threshold dan arah nilai (garis tinggi / rendah) dihitung sendiri.
 * Jadi robot HARUS diletakkan tepat di atas garis saat simulasi dimulai.
 */

#include <math.h>
#include <stdio.h>
#include <webots/robot.h>
#include <webots/motor.h>
#include <webots/distance_sensor.h>

#define TIME_STEP 32

/* --- Parameter kecepatan (rad/s). Ubah lalu Build ulang (Ctrl+B) --- */
#define BASE_SPEED   4.0  /* kecepatan dasar saat lurus                           */
#define KOREKSI      1.2  /* selisih kecepatan saat koreksi (L saja / R saja)    */
#define BELOK        2.6  /* selisih kecepatan saat belok terkendali (LC / CR)   */
#define SPEED_LURUS_PELAN 2.0 /* kecepatan saat 111 / 101                      */
#define SPEED_CARI   2.0  /* kecepatan putar saat mencari garis                  */
#define CARI_MAKS_LANGKAH 120 /* batas mencari (120 x 32 ms = sekitar 3,8 detik) */

/* --- Parameter sensor --- */
#define CAL_STEPS    20   /* langkah kalibrasi saat robot diam                    */
#define THRESHOLD_DEFAULT 175.0 /* dipakai jika kalibrasi gagal                  */
#define PRINT_EVERY  15   /* cetak tabel tiap 15 langkah, dan tiap kondisi berubah */

static WbDeviceTag mo_kiri, mo_kanan;
static double v_maks;

static void atur_motor(double kiri, double kanan) {
  if (kiri > v_maks) kiri = v_maks;
  if (kiri < -v_maks) kiri = -v_maks;
  if (kanan > v_maks) kanan = v_maks;
  if (kanan < -v_maks) kanan = -v_maks;
  wb_motor_set_velocity(mo_kiri, kiri);
  wb_motor_set_velocity(mo_kanan, kanan);
}

int main(int argc, char **argv) {
  wb_robot_init();

  mo_kiri = wb_robot_get_device("left wheel motor");
  mo_kanan = wb_robot_get_device("right wheel motor");
  wb_motor_set_position(mo_kiri, INFINITY);
  wb_motor_set_position(mo_kanan, INFINITY);
  v_maks = wb_motor_get_max_velocity(mo_kiri);
  atur_motor(0.0, 0.0);

  WbDeviceTag s_ki = wb_robot_get_device("sen_ki");
  WbDeviceTag s_t = wb_robot_get_device("sen_t");
  WbDeviceTag s_ka = wb_robot_get_device("sen_ka");
  wb_distance_sensor_enable(s_ki, TIME_STEP);
  wb_distance_sensor_enable(s_t, TIME_STEP);
  wb_distance_sensor_enable(s_ka, TIME_STEP);

  int step = 0;
  double sum_garis = 0.0, sum_lantai = 0.0; /* untuk kalibrasi */
  int n_cal = 0;
  double threshold = THRESHOLD_DEFAULT;
  int garis_tinggi = 1; /* 1: nilai di atas garis > nilai di lantai */

  int terakhir = 0;       /* sisi terakhir garis terlihat: -1 kiri, +1 kanan, 0 belum ada */
  int langkah_cari = 0;   /* lama robot mencari garis */
  int kondisi_lalu = -1;

  printf("t(s)   | ki      t       ka      | LCR | kondisi                | v_kiri  v_kanan\n");

  while (wb_robot_step(TIME_STEP) != -1) {
    double ki = wb_distance_sensor_get_value(s_ki);
    double t = wb_distance_sensor_get_value(s_t);
    double ka = wb_distance_sensor_get_value(s_ka);
    double waktu = wb_robot_get_time();

    /* --- Tahap 1: kalibrasi, robot diam --- */
    if (step < CAL_STEPS) {
      if (step >= CAL_STEPS / 2) { /* separuh awal dibuang, tunggu sensor stabil */
        sum_garis += t;
        sum_lantai += (ki + ka) / 2.0;
        n_cal++;
      }
      step++;
      if (step == CAL_STEPS) {
        double garis = sum_garis / n_cal, lantai = sum_lantai / n_cal;
        if (fabs(garis - lantai) > 30.0) {
          threshold = (garis + lantai) / 2.0;
          garis_tinggi = garis > lantai;
          printf("Kalibrasi: garis = %.1f, lantai = %.1f, threshold = %.1f (garis %s)\n", garis, lantai, threshold,
                 garis_tinggi ? "tinggi" : "rendah");
        } else {
          printf("PERINGATAN kalibrasi gagal (garis = %.1f, lantai = %.1f). Pakai threshold %.1f. "
                 "Pastikan robot tepat di atas garis saat mulai.\n", garis, lantai, THRESHOLD_DEFAULT);
        }
      }
      continue;
    }

    /* --- Tahap 2: ubah nilai sensor jadi 0/1 --- */
    int L = garis_tinggi ? (ki > threshold) : (ki < threshold);
    int C = garis_tinggi ? (t > threshold) : (t < threshold);
    int R = garis_tinggi ? (ka > threshold) : (ka < threshold);
    int kode = L * 4 + C * 2 + R;
    /* --- Tahap 3: pilih perilaku sesuai tabel --- */
    double kiri = 0.0, kanan = 0.0;
    const char *nama = "";

    if (kode == 0) { /* 000: tidak ada sensor yang melihat garis */
      langkah_cari++;
      if (langkah_cari > CARI_MAKS_LANGKAH) {
        kiri = 0.0;
        kanan = 0.0;
        nama = "000 garis hilang: BERHENTI";
      } else if (terakhir <= 0) { /* garis terakhir di kiri: putar ke kiri */
        kiri = -SPEED_CARI;
        kanan = SPEED_CARI;
        nama = "000 cari garis (putar kiri)";
      } else {
        kiri = SPEED_CARI;
        kanan = -SPEED_CARI;
        nama = "000 cari garis (putar kanan)";
      }
    } else {
      langkah_cari = 0;
      switch (kode) {
        case 2: /* 010 */
          kiri = BASE_SPEED;
          kanan = BASE_SPEED;
          nama = "010 lurus";
          break;
        case 4: /* 100 */
          kiri = BASE_SPEED - KOREKSI;
          kanan = BASE_SPEED + KOREKSI;
          nama = "100 koreksi kiri";
          terakhir = -1;
          break;
        case 1: /* 001 */
          kiri = BASE_SPEED + KOREKSI;
          kanan = BASE_SPEED - KOREKSI;
          nama = "001 koreksi kanan";
          terakhir = 1;
          break;
        case 6: /* 110 */
          kiri = BASE_SPEED - BELOK;
          kanan = BASE_SPEED + BELOK;
          nama = "110 belok kiri terkendali";
          terakhir = -1;
          break;
        case 3: /* 011 */
          kiri = BASE_SPEED + BELOK;
          kanan = BASE_SPEED - BELOK;
          nama = "011 belok kanan terkendali";
          terakhir = 1;
          break;
        default: /* 111 atau 101 */
          kiri = SPEED_LURUS_PELAN;
          kanan = SPEED_LURUS_PELAN;
          nama = (kode == 7) ? "111 lurus pelan" : "101 lurus pelan";
          break;
      }
    }
    atur_motor(kiri, kanan);
    /* --- Tahap 4: cetak tabel --- */
    if (kode != kondisi_lalu || step % PRINT_EVERY == 0)
      printf("%6.2f | %6.1f %6.1f %6.1f | %d%d%d | %-26s | %6.2f %6.2f\n", waktu, ki, t, ka, L, C, R, nama, kiri, kanan);
    kondisi_lalu = kode;
    step++;
  }
  wb_robot_cleanup();
  return 0;
}