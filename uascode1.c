/*Nama : Krisna Sanjaya
 *NIM  : 24080960001
 *Kelas: TIF-5D
 
 * File:        uascode1.c
 * Description: Robot e-puck menghindari rintangan dan menuju area tujuan.
 *
 * Perilaku (sesuai ketentuan Project-1):
 *   1. Tidak ada rintangan          -> maju (sedikit diarahkan ke tujuan)
 *   2. Rintangan di depan           -> kecepatan dikurangi
 *   3. Rintangan terlalu dekat      -> BERHENTI sementara
 *   4. Arah belok                   -> dari pembacaan sensor kiri dan kanan
 *   5. Setelah lewat                -> maju lagi
 *   6. Tidak memakai pola belok tetap: arah dan lama belok mengikuti sensor
 *
 * Catatan soal (kalibrasi dan sensor tidak valid):
 *   - KALIBRASI: robot diam beberapa detik, nilai sensor saat tidak ada benda
 *     dicatat sebagai nilai dasar. Semua ambang dihitung relatif terhadap nilai
 *     dasar itu (bukan angka tetap).
 *   - ARAH NILAI: BESAR_ARTINYA_DEKAT = 1 berarti nilai sensor makin besar =
 *     benda makin dekat (benar untuk e-puck di Webots). Jika sensor Anda
 *     kebalikannya, ubah menjadi 0.
 *   - SENSOR TIDAK VALID (NaN, tak hingga, negatif, terlalu besar): sensor itu
 *     diabaikan. Jika dua atau lebih sensor depan rusak, robot berhenti sampai
 *     sensor pulih. Jika satu rusak, robot berjalan separuh kecepatan.
 *   - ANTI-JEBAKAN: jika robot nyaris tidak berpindah selama beberapa detik,
 *     robot mundur dan berbelok ke arah yang berlawanan dengan belok terakhir.
 *
 * Tujuan: posisi tujuan dibaca dari GPS (GOAL_X, GOAL_Y). Jika GPS tidak ada,
 * robot tetap menghindari rintangan, hanya saja tidak tahu kapan sampai.
 */

#include <math.h>
#include <stdio.h>
#include <webots/distance_sensor.h>
#include <webots/gps.h>
#include <webots/motor.h>
#include <webots/robot.h>

#define TIME_STEP 64

/* ---------- Kecepatan motor (rad/s) ---------- */
#define KECEPATAN_NORMAL 3.0
#define KECEPATAN_PELAN 1.5
#define KECEPATAN_BELOK 2.0
#define KECEPATAN_MUNDUR 2.0

/* ---------- Durasi (jumlah langkah, 1 langkah = 64 ms) ---------- */
#define LANGKAH_KALIBRASI 20      /* robot diam + ukur nilai dasar (sekitar 1,3 detik) */
#define SAMPEL_KALIBRASI 10       /* sampel terakhir yang dirata-ratakan */
#define LANGKAH_BERHENTI 8        /* berhenti sementara (sekitar 0,5 detik) */
#define LANGKAH_MUNDUR 10
#define LANGKAH_BELOK_MIN 14
#define LANGKAH_BELOK_MAKS 54
#define LANGKAH_LEPAS 22          /* maju lurus setelah belok */
#define LANGKAH_JEBAKAN_MUNDUR 14
#define LANGKAH_JEBAKAN_BELOK 34
#define LANGKAH_CEK_JEBAKAN 100   /* jendela pemeriksaan jebakan (sekitar 6,4 detik) */
#define JARAK_MIN_JEBAKAN 0.04    /* jika berpindah kurang dari ini (m) dianggap terjebak */

/* ---------- Sensor ---------- */
#define BESAR_ARTINYA_DEKAT 1
#define DELTA_PELAN 35.0     /* kenaikan nilai dari nilai dasar -> mulai melambat */
#define DELTA_BERHENTI 78.0  /* kenaikan nilai dari nilai dasar -> berhenti */
#define SELISIH_SEIMBANG 5.0 /* selisih kiri-kanan di bawah ini dianggap sama */
#define NILAI_MAKS_VALID 10000.0
#define JUMLAH_PS 8

/* ---------- Tujuan ---------- */
#define GOAL_X 0.75
#define GOAL_Y 0.75
#define GOAL_RADIUS 0.12
#define KP_TUJUAN 0.8    /* seberapa kuat robot diarahkan ke tujuan saat jalur kosong */
#define BIAS_MAKS 1.0

#define PRINT_EVERY 8

typedef enum {
  S_KALIBRASI,
  S_MAJU,
  S_BERHENTI,
  S_MUNDUR,
  S_BELOK,
  S_LEPAS,
  S_JEBAKAN,
  S_SENSOR_ERROR,
  S_TUJUAN
} Keadaan;

static const char *NAMA_KEADAAN[] = {"KALIBRASI", "MAJU", "BERHENTI", "MUNDUR", "BELOK", "LEPAS", "JEBAKAN", "SENSOR_ERROR", "TUJUAN"};
static const char *NAMA_PS[JUMLAH_PS] = {"ps0", "ps1", "ps2", "ps3", "ps4", "ps5", "ps6", "ps7"};

static WbDeviceTag mo_kiri, mo_kanan;
static double kecepatan_maks;

static void atur_motor(double kiri, double kanan) {
  if (kiri > kecepatan_maks) kiri = kecepatan_maks;
  if (kiri < -kecepatan_maks) kiri = -kecepatan_maks;
  if (kanan > kecepatan_maks) kanan = kecepatan_maks;
  if (kanan < -kecepatan_maks) kanan = -kecepatan_maks;
  wb_motor_set_velocity(mo_kiri, kiri);
  wb_motor_set_velocity(mo_kanan, kanan);
}

static int nilai_valid(double v) {
  return !isnan(v) && !isinf(v) && v >= 0.0 && v <= NILAI_MAKS_VALID;
}

static double maks(double a, double b) { return a > b ? a : b; }

static double normalisasi_sudut(double a) {
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}

/* Arah belok: +1 = belok kiri, -1 = belok kanan. Pilih sisi yang lebih kosong. */
static int pilih_arah(double kiri, double kanan, int arah_terakhir) {
  if (kanan > kiri + SELISIH_SEIMBANG) return +1; /* kanan lebih dekat -> belok kiri */
  if (kiri > kanan + SELISIH_SEIMBANG) return -1; /* kiri lebih dekat -> belok kanan */
  return -arah_terakhir;                          /* seimbang: bergantian agar tidak mondar-mandir */
}

int main(int argc, char **argv) {
  wb_robot_init();

  mo_kiri = wb_robot_get_device("left wheel motor");
  mo_kanan = wb_robot_get_device("right wheel motor");
  wb_motor_set_position(mo_kiri, INFINITY);
  wb_motor_set_position(mo_kanan, INFINITY);
  kecepatan_maks = wb_motor_get_max_velocity(mo_kiri);
  atur_motor(0.0, 0.0);

  WbDeviceTag ps[JUMLAH_PS];
  for (int i = 0; i < JUMLAH_PS; i++) {
    ps[i] = wb_robot_get_device(NAMA_PS[i]);
    wb_distance_sensor_enable(ps[i], TIME_STEP);
  }

  WbDeviceTag gps = wb_robot_get_device("gps");
  int ada_gps = (gps != 0);
  if (ada_gps) wb_gps_enable(gps, TIME_STEP);

  Keadaan keadaan = S_KALIBRASI;
  Keadaan keadaan_sebelum_error = S_MAJU;
  int langkah = 0;      /* langkah total */
  int cnt = 0;          /* penghitung di dalam satu keadaan */
  int arah_belok = 1;   /* +1 kiri, -1 kanan */
  int pulih = 0;        /* penghitung sensor pulih */

  double dasar[JUMLAH_PS] = {0};
  int sampel_ok[JUMLAH_PS] = {0};
  int sensor_ok[JUMLAH_PS] = {0}; /* sensor lolos kalibrasi */

  double heading = 0.0;
  int heading_ok = 0;
  double pos_lalu_x = 0.0, pos_lalu_y = 0.0;
  int pos_lalu_ok = 0;
  double jebak_x = 0.0, jebak_y = 0.0;
  int jebak_ok = 0, jebak_cnt = 0;
  int info_gps_tercetak = 0;

  while (wb_robot_step(TIME_STEP) != -1) {
    langkah++;

    /* ---------- Baca sensor ---------- */
    double v[JUMLAH_PS];
    int valid[JUMLAH_PS];
    for (int i = 0; i < JUMLAH_PS; i++) {
      v[i] = wb_distance_sensor_get_value(ps[i]);
      valid[i] = nilai_valid(v[i]);
    }

    /* ---------- Baca GPS ---------- */
    double px = 0.0, py = 0.0;
    int gps_ok = 0;
    if (ada_gps) {
      const double *p = wb_gps_get_values(gps);
      if (p != NULL && nilai_valid(fabs(p[0])) && nilai_valid(fabs(p[1]))) {
        px = p[0];
        py = p[1];
        gps_ok = 1;
      }
    }
    if (!gps_ok && !info_gps_tercetak && langkah > 5) {
      printf("PERINGATAN: GPS tidak tersedia/valid. Robot tetap menghindari rintangan tanpa deteksi tujuan.\n");
      info_gps_tercetak = 1;
    }

    /* ---------- Tahap 1: kalibrasi (robot diam) ---------- */
    if (keadaan == S_KALIBRASI) {
      atur_motor(0.0, 0.0);
      if (langkah > LANGKAH_KALIBRASI - SAMPEL_KALIBRASI) {
        for (int i = 0; i < JUMLAH_PS; i++) {
          if (valid[i]) {
            dasar[i] += v[i];
            sampel_ok[i]++;
          }
        }
      }
      if (langkah >= LANGKAH_KALIBRASI) {
        int jml_ok = 0;
        printf("KALIBRASI selesai. Nilai dasar (tanpa benda): ");
        for (int i = 0; i < JUMLAH_PS; i++) {
          if (sampel_ok[i] >= SAMPEL_KALIBRASI / 2) {
            dasar[i] /= sampel_ok[i];
            sensor_ok[i] = 1;
            jml_ok++;
            printf("ps%d=%.0f ", i, dasar[i]);
          } else {
            sensor_ok[i] = 0;
            printf("ps%d=TIDAK VALID ", i);
          }
        }
        printf("\nAmbang: pelan jika kenaikan >= %.0f, berhenti jika >= %.0f. Arah nilai: %s.\n", DELTA_PELAN, DELTA_BERHENTI,
               BESAR_ARTINYA_DEKAT ? "besar = dekat" : "kecil = dekat");
        if (jml_ok == 0) printf("PERINGATAN: tidak ada sensor yang valid saat kalibrasi.\n");
        keadaan = S_MAJU;
        cnt = 0;
      }
      continue;
    }

    /* ---------- Hitung seberapa dekat tiap sensor (kenaikan dari nilai dasar) ---------- */
    double d[JUMLAH_PS];
    int tak_valid[JUMLAH_PS];
    for (int i = 0; i < JUMLAH_PS; i++) {
      tak_valid[i] = !(valid[i] && sensor_ok[i]);
      if (tak_valid[i]) {
        d[i] = 0.0;
        continue;
      }
      d[i] = BESAR_ARTINYA_DEKAT ? (v[i] - dasar[i]) : (dasar[i] - v[i]);
      if (d[i] < 0.0) d[i] = 0.0;
    }

    /* Depan: ps0, ps7 (lurus), ps1, ps6 (diagonal). Samping ikut dihitung 80% agar sudut dinding terdeteksi. */
    double depan = maks(maks(d[0], d[7]), maks(d[1], d[6]));
    depan = maks(depan, 0.8 * maks(d[2], d[5]));
    double kanan = d[0] + d[1] + d[2];
    double kiri = d[5] + d[6] + d[7];
    double belakang = maks(d[3], d[4]);

    int depan_rusak = tak_valid[0] + tak_valid[1] + tak_valid[6] + tak_valid[7];

    /* ---------- Penanganan sensor tidak valid ---------- */
    if (depan_rusak >= 2) {
      if (keadaan != S_SENSOR_ERROR && keadaan != S_TUJUAN) {
        printf("PERINGATAN: %d sensor depan tidak valid -> robot berhenti sampai sensor pulih.\n", depan_rusak);
        keadaan_sebelum_error = keadaan;
        keadaan = S_SENSOR_ERROR;
        pulih = 0;
      }
    } else if (keadaan == S_SENSOR_ERROR) {
      if (++pulih >= 5) {
        printf("Sensor depan pulih -> melanjutkan.\n");
        keadaan = S_MAJU;
        (void)keadaan_sebelum_error;
        cnt = 0;
      }
    }
    double faktor = (depan_rusak == 1) ? 0.5 : 1.0; /* satu sensor depan rusak -> hati-hati */

    /* ---------- Cek tujuan ---------- */
    if (gps_ok && keadaan != S_TUJUAN) {
      double jarak = hypot(GOAL_X - px, GOAL_Y - py);
      if (jarak < GOAL_RADIUS) {
        printf("TUJUAN TERCAPAI pada x = %.2f, y = %.2f (jarak ke pusat tujuan %.2f m). Robot berhenti.\n", px, py, jarak);
        keadaan = S_TUJUAN;
      }
    }

    /* ---------- Perkiraan arah hadap dari gerakan GPS (hanya saat maju lurus) ---------- */
    if (gps_ok && keadaan == S_MAJU && langkah % 4 == 0) {
      if (pos_lalu_ok) {
        double dx = px - pos_lalu_x, dy = py - pos_lalu_y;
        if (hypot(dx, dy) > 0.005) { /* cukup kecil agar tetap bekerja saat robot berjalan pelan */
          heading = atan2(dy, dx);
          heading_ok = 1;
        }
      }
      pos_lalu_x = px;
      pos_lalu_y = py;
      pos_lalu_ok = 1;
    }
    if (keadaan != S_MAJU) pos_lalu_ok = 0;

    /* ---------- Deteksi terjebak ---------- */
    if (gps_ok && keadaan != S_SENSOR_ERROR && keadaan != S_TUJUAN && keadaan != S_JEBAKAN) {
      if (!jebak_ok) {
        jebak_x = px;
        jebak_y = py;
        jebak_ok = 1;
        jebak_cnt = 0;
      } else if (++jebak_cnt >= LANGKAH_CEK_JEBAKAN) {
        if (hypot(px - jebak_x, py - jebak_y) < JARAK_MIN_JEBAKAN) {
          printf("Terjebak (hampir tidak berpindah) -> mundur dan belok ke arah berlawanan.\n");
          arah_belok = -arah_belok;
          keadaan = S_JEBAKAN;
          cnt = 0;
          heading_ok = 0;
        }
        jebak_x = px;
        jebak_y = py;
        jebak_cnt = 0;
      }
    }

    /* ---------- Mesin keadaan ---------- */
    double kec_kiri = 0.0, kec_kanan = 0.0;

    switch (keadaan) {
      case S_MAJU:
        if (depan >= DELTA_BERHENTI) {
          keadaan = S_BERHENTI; /* terlalu dekat: berhenti sementara */
          cnt = 0;
        } else if (depan >= DELTA_PELAN) {
          kec_kiri = kec_kanan = KECEPATAN_PELAN; /* ada rintangan di depan: melambat */
        } else {
          double bias = 0.0; /* jalur kosong: arahkan perlahan ke tujuan */
          if (gps_ok && heading_ok) {
            double sudut_tujuan = atan2(GOAL_Y - py, GOAL_X - px);
            bias = KP_TUJUAN * normalisasi_sudut(sudut_tujuan - heading);
            if (bias > BIAS_MAKS) bias = BIAS_MAKS;
            if (bias < -BIAS_MAKS) bias = -BIAS_MAKS;
          }
          kec_kiri = KECEPATAN_NORMAL - bias;
          kec_kanan = KECEPATAN_NORMAL + bias;
        }
        break;

      case S_BERHENTI:
        /* diam; setelah selesai, baca sensor lalu pilih arah belok */
        if (++cnt >= LANGKAH_BERHENTI) {
          arah_belok = pilih_arah(kiri, kanan, arah_belok);
          heading_ok = 0;
          printf("Rintangan dekat (depan=%.0f, kiri=%.0f, kanan=%.0f) -> belok %s.\n", depan, kiri, kanan, arah_belok > 0 ? "KIRI" : "KANAN");
          keadaan = S_MUNDUR;
          cnt = 0;
        }
        break;

      case S_MUNDUR:
        kec_kiri = kec_kanan = -KECEPATAN_MUNDUR;
        /* jika belakang juga dekat, langsung berbelok */
        if (++cnt >= LANGKAH_MUNDUR || belakang >= DELTA_BERHENTI) {
          keadaan = S_BELOK;
          cnt = 0;
        }
        break;

      case S_BELOK:
        kec_kiri = -arah_belok * KECEPATAN_BELOK;
        kec_kanan = arah_belok * KECEPATAN_BELOK;
        ++cnt;
        if ((cnt >= LANGKAH_BELOK_MIN && depan < DELTA_PELAN) || cnt >= LANGKAH_BELOK_MAKS) {
          keadaan = S_LEPAS;
          cnt = 0;
        }
        break;

      case S_LEPAS:
        kec_kiri = kec_kanan = (depan >= DELTA_PELAN) ? KECEPATAN_PELAN : KECEPATAN_NORMAL;
        if (++cnt >= LANGKAH_LEPAS || depan >= DELTA_BERHENTI) {
          keadaan = S_MAJU;
          cnt = 0;
        }
        break;

      case S_JEBAKAN:
        if (cnt < LANGKAH_JEBAKAN_MUNDUR) {
          kec_kiri = kec_kanan = -KECEPATAN_MUNDUR;
        } else {
          kec_kiri = -arah_belok * KECEPATAN_BELOK;
          kec_kanan = arah_belok * KECEPATAN_BELOK;
        }
        if (++cnt >= LANGKAH_JEBAKAN_MUNDUR + LANGKAH_JEBAKAN_BELOK) {
          keadaan = S_LEPAS;
          cnt = 0;
        }
        break;

      case S_SENSOR_ERROR:
      case S_TUJUAN:
      case S_KALIBRASI:
      default:
        break; /* diam */
    }

    atur_motor(kec_kiri * faktor, kec_kanan * faktor);

    if (langkah % PRINT_EVERY == 0)
      printf("%-12s depan=%5.0f kiri=%5.0f kanan=%5.0f | motor kiri=%5.2f kanan=%5.2f | x=%5.2f y=%5.2f\n", NAMA_KEADAAN[keadaan], depan,
             kiri, kanan, kec_kiri * faktor, kec_kanan * faktor, px, py);
  }

  wb_robot_cleanup();
  return 0;
}