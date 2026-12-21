/*Nama : Krisna Sanjaya
*NIM  : 24080960001
*Kelas: Robotika
*Projec-3
 *

 * File:        uascode3.c
 * Description: Project-3 - Line follower e-puck dengan kendali PID, navigasi
 *              persimpangan, dan mode pemulihan (recovery) termasuk mundur.
 *              Pengembangan dari controller PID 2 sensor milik penulis.
 *
 * Perangkat:
 *   Motor  : "left wheel motor", "right wheel motor"
 *   Sensor : 5 sensor garis berjajar: "sen_kiri2", "sen_kiri1", "sen_tengah", "sen_kanan1", "sen_kanan2"
 *   Odometri roda: "left wheel sensor", "right wheel sensor"
 *
 * PEMISAHAN TUGAS (sesuai catatan soal):
 *   1. PID      : hanya menjaga robot tetap di garis. Masukannya error posisi garis e(t),
 *                 keluarannya koreksi kecepatan u(t):
 *                     u = Kp*e + Ki*integral(e dt) + Kd*de/dt
 *                     motor kiri = v - u,  motor kanan = v + u     (u > 0: belok kiri)
 *   2. NAVIGASI : memilih cabang di persimpangan berdasarkan urutan perintah NAV[].
 *                 Saat di persimpangan PID dimatikan sementara.
 *   3. RECOVERY : garis hilang -> cari garis; celah garis dilewati; jalan buntu ->
 *                 MUNDUR ke titik aman lalu putar balik. Mundur BUKAN keluaran PID.
 *
 * Cara memilih percobaan tuning: ubah PERCOBAAN di bawah, Build, Reload World, Play.
 *   0 = awal (belum tuning)   1 = P saja   2 = P + D   3 = PID lengkap (hasil tuning)
 * Di akhir lintasan Console mencetak ringkasan (waktu tempuh, keluar jalur, osilasi)
 * yang bisa langsung disalin ke tabel pengujian.
 */

#include <math.h>
#include <stdio.h>
#include <webots/distance_sensor.h>
#include <webots/gps.h>
#include <webots/motor.h>
#include <webots/position_sensor.h>
#include <webots/robot.h>
#include <webots/supervisor.h>

#define TIME_STEP 32

/* ====================== PARAMETER PID (percobaan tuning) ====================== */
#define PERCOBAAN 3

#if PERCOBAAN == 0
#define KP 12.0
#define KI 0.0
#define KD 0.0
#elif PERCOBAAN == 1
#define KP 4.0
#define KI 0.0
#define KD 0.0
#elif PERCOBAAN == 2
#define KP 4.0
#define KI 0.0
#define KD 0.12
#else
#define KP 4.0
#define KI 0.5
#define KD 0.12
#endif

#define I_MAX 0.6       /* batas integral (anti-windup) */
#define D_FILTER 0.5    /* 0..1, makin besar turunan makin halus */

/* ====================== KECEPATAN ====================== */
#define BASE_SPEED 3.5      /* kecepatan dasar kedua roda (rad/s), maksimum e-puck 6.28 */
#define SLOW_FACTOR 0.45    /* makin besar error, makin pelan: v = BASE*(1 - SLOW_FACTOR*|e|) */
#define PASS_SPEED 2.0      /* maju lurus melewati titik persimpangan */
#define PIVOT_SPEED 2.0     /* putar di tempat saat berbelok di persimpangan */
#define CREEP_SPEED 1.8     /* merayap saat mencari garis di celah */
#define REVERSE_SPEED 2.5   /* kecepatan mundur */

/* ====================== SENSOR ====================== */
#define JUMLAH_SENSOR 5
#define JARAK_SENSOR 0.015  /* jarak antar sensor (m); sensor kiri paling +, kanan paling - */
#define LANGKAH_KALIBRASI 50
#define SAMPEL_KALIBRASI 10
#define KONTRAS_MIN 30.0
#define NILAI_PUTIH_CADANGAN 90.0
#define NILAI_HITAM_CADANGAN 260.0
#define SUM_MIN 0.35        /* jumlah pembacaan minimal agar dianggap melihat garis */
#define ON_BATAS 0.5        /* sensor dianggap di atas garis jika nilai ternormalisasi > ini */

/* ====================== GEOMETRI ROBOT & NAVIGASI ====================== */
#define RODA_R 0.0205
#define AS_RODA 0.052
#define JARAK_KE_PUSAT 0.04     /* maju sejak terdeteksi persimpangan sampai as roda di pusatnya (m) */
#define JARAK_COOLDOWN 0.07     /* setelah melewati persimpangan, abaikan persimpangan sejauh ini (m) */
#define SUDUT_MIN_BELOK 1.05    /* putar minimal 60 derajat sebelum boleh berhenti (rad) */
#define SUDUT_MAKS_BELOK 2.10   /* batas putar belok (rad) */
#define MUNDUR_PERINTAH 0.10    /* jarak mundur untuk perintah NAV_MUNDUR (m) */

/* ====================== PEMULIHAN (RECOVERY) ====================== */
#define LANGKAH_HILANG 3        /* garis dianggap hilang setelah sekian langkah berturut-turut */
#define CELAH_MAKS 0.18         /* jarak maksimum merayap lurus mencari garis (m) */
#define SUDUT_CARI 1.9          /* batas putar saat mencari garis di sisi hilangnya (rad) */
#define PEMULIHAN_MAKS 4        /* lebih dari ini -> berhenti aman */

/* Zona area pemulihan (untuk membedakan "keluar jalur" dengan celah/teluk yang disengaja) */
#define ZONA_X_MIN 0.18
#define ZONA_X_MAX 0.52
#define ZONA_Y_MIN -0.40
#define ZONA_Y_MAX -0.20

/* ====================== URUTAN NAVIGASI PERSIMPANGAN ====================== */
typedef enum { NAV_LURUS, NAV_KIRI, NAV_KANAN, NAV_MUNDUR } Navigasi;
/* Urutan persimpangan yang ditemui robot sepanjang lintasan (berlawanan arah jarum jam):
 *   I1 (bawah, kunjungan 1) : LURUS  -> langsung melewati persimpangan (tanpa mundur)
 *   I1 (bawah, kunjungan 2) : LURUS  -> lanjut mengelilingi lobe kanan
 *   I2 (atas)               : LURUS  -> lanjut mengelilingi lobe kiri
 *   I1 (bawah, kunjungan 3) : KANAN  -> masuk ke selatan = AREA PEMULIHAN (celah lalu teluk buntu),
 *                                      mundur ke titik aman, putar balik
 *   I2 (atas, dari selatan) : LURUS  -> menuju kotak finish
 * Persimpangan setelah daftar habis: LURUS.
 */
static const Navigasi NAV[] = {NAV_LURUS, NAV_LURUS, NAV_LURUS};
#define JUMLAH_NAV ((int)(sizeof(NAV) / sizeof(NAV[0])))
static const char *NAMA_NAV[] = {"LURUS", "KIRI", "KANAN", "MUNDUR"};

typedef enum {
  M_KALIBRASI,
  M_PID,
  M_MAJU_PUSAT,      /* maju sampai as roda di pusat persimpangan */
  M_BELOK,           /* putar di tempat sesuai perintah navigasi */
  M_MUNDUR_PERINTAH, /* mundur atas perintah navigasi */
  M_CARI_SISI,       /* garis hilang: putar mencari di sisi terakhir garis terlihat */
  M_CARI_BALIK,      /* putar kembali ke arah semula */
  M_CELAH,           /* merayap lurus melewati celah */
  M_MUNDUR_AMAN,     /* mundur menuju titik aman */
  M_PUTAR_BALIK,     /* putar 180 derajat */
  M_SELESAI,
  M_BERHENTI
} Mode;
static const char *NAMA_MODE[] = {"KALIBRASI", "PID", "MAJU_PUSAT", "BELOK", "MUNDUR_CMD", "CARI_SISI", "CARI_BALIK", "CELAH", "MUNDUR_AMAN", "PUTAR_BALIK", "SELESAI", "BERHENTI"};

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

static int nilai_valid(double v) { return !isnan(v) && !isinf(v) && v >= 0.0 && v <= 10000.0; }

int main(int argc, char **argv) {
  wb_robot_init();

  /* Paksa robot mulai di START (supervisor TRUE di world), apa pun pose yang tersimpan */
  {
    WbNodeRef diri = wb_supervisor_node_get_self();
    if (diri) {
      const double pos_awal[3] = {0.62, -0.85, 0.002};
      const double rot_awal[4] = {0.0, 0.0, 1.0, 3.14159};
      wb_supervisor_field_set_sf_vec3f(wb_supervisor_node_get_field(diri, "translation"), pos_awal);
      wb_supervisor_field_set_sf_rotation(wb_supervisor_node_get_field(diri, "rotation"), rot_awal);
      wb_supervisor_node_reset_physics(diri);
    }
  }

  mo_kiri = wb_robot_get_device("left wheel motor");
  mo_kanan = wb_robot_get_device("right wheel motor");
  wb_motor_set_position(mo_kiri, INFINITY);
  wb_motor_set_position(mo_kanan, INFINITY);
  kecepatan_maks = wb_motor_get_max_velocity(mo_kiri);
  atur_motor(0.0, 0.0);

  WbDeviceTag sen[JUMLAH_SENSOR];
  static const char *NAMA_SEN[JUMLAH_SENSOR] = {"sen_kiri2", "sen_kiri1", "sen_tengah", "sen_kanan1", "sen_kanan2"};
  /* posisi tiap sensor terhadap tengah robot (m); positif = kiri */
  double ypos[JUMLAH_SENSOR];
  for (int i = 0; i < JUMLAH_SENSOR; i++) {
    sen[i] = wb_robot_get_device(NAMA_SEN[i]);
    wb_distance_sensor_enable(sen[i], TIME_STEP);
    ypos[i] = (2 - i) * JARAK_SENSOR;
  }
  WbDeviceTag enc_ki = wb_robot_get_device("left wheel sensor");
  WbDeviceTag enc_ka = wb_robot_get_device("right wheel sensor");
  wb_position_sensor_enable(enc_ki, TIME_STEP);
  wb_position_sensor_enable(enc_ka, TIME_STEP);
  WbDeviceTag gps = wb_robot_get_device("gps");
  if (gps) wb_gps_enable(gps, TIME_STEP);

  FILE *csv = fopen("hasil_pid.csv", "w");
  if (csv) fprintf(csv, "waktu_s,mode,bit_1_5,error,P,I,D,u,motor_kiri,motor_kanan,navigasi_ke,x,y\n");

  const double dt = TIME_STEP / 1000.0;

  /* kalibrasi */
  double jml[JUMLAH_SENSOR] = {0};
  int n_kal = 0;
  double putih = NILAI_PUTIH_CADANGAN, hitam = NILAI_HITAM_CADANGAN;

  /* odometri */
  double enc_ki_lalu = 0.0, enc_ka_lalu = 0.0;
  int enc_awal = 1;
  double s = 0.0;       /* jarak tempuh bertanda (m): maju +, mundur - */
  double yaw_acc = 0.0; /* putaran terakumulasi sejak awal gerakan putar (rad, + = ke kiri) */

  /* PID */
  double integral = 0.0, e_lalu = 0.0, d_filt = 0.0, e_terakhir = 0.0;
  int arah_error_terakhir = 0;

  /* navigasi / pemulihan */
  Mode mode = M_KALIBRASI;
  int nav_idx = 0;
  int semua_on_cnt = 0;
  double s_ref = 0.0, s_aman = 0.0, s_sejak_nav = 1e9;
  double s_hilang = 0.0;
  int hilang_cnt = 0, jeda = 0, fase = 0, dir_putar = 1, pemulihan = 0;
  Navigasi perintah = NAV_LURUS;

  /* metrik */
  int langkah = 0;
  double t_mulai = -1.0, t_selesai = -1.0;
  int jml_keluar_jalur = 0, jml_pemulihan = 0, jml_persimpangan = 0;
  int pembalikan = 0, tanda_lalu = 0;
  double jarak_pid = 0.0, jml_e2 = 0.0;
  long n_e = 0;
  double px = 0.0, py = 0.0;

  while (wb_robot_step(TIME_STEP) != -1) {
    langkah++;
    double t = wb_robot_get_time();

    /* ---------- sensor ---------- */
    double v[JUMLAH_SENSOR];
    int semua_valid = 1;
    for (int i = 0; i < JUMLAH_SENSOR; i++) {
      v[i] = wb_distance_sensor_get_value(sen[i]);
      if (!nilai_valid(v[i])) semua_valid = 0;
    }

    /* ---------- odometri ---------- */
    double p_ki = wb_position_sensor_get_value(enc_ki), p_ka = wb_position_sensor_get_value(enc_ka);
    double ds = 0.0, dyaw = 0.0;
    if (!isnan(p_ki) && !isnan(p_ka)) {
      if (!enc_awal) {
        double dki = (p_ki - enc_ki_lalu) * RODA_R, dka = (p_ka - enc_ka_lalu) * RODA_R;
        ds = 0.5 * (dki + dka);
        dyaw = (dka - dki) / AS_RODA;
      }
      enc_ki_lalu = p_ki;
      enc_ka_lalu = p_ka;
      enc_awal = 0;
    }
    s += ds;
    yaw_acc += dyaw;
    if (ds > 0.0) s_sejak_nav += ds;

    if (gps) {
      const double *p = wb_gps_get_values(gps);
      if (p && !isnan(p[0]) && !isnan(p[1])) {
        px = p[0];
        py = p[1];
      }
    }

    /* ---------- tahap kalibrasi ---------- */
    if (mode == M_KALIBRASI) {
      atur_motor(0.0, 0.0);
      if (langkah > LANGKAH_KALIBRASI - SAMPEL_KALIBRASI && semua_valid) {
        for (int i = 0; i < JUMLAH_SENSOR; i++) jml[i] += v[i];
        n_kal++;
      }
      if (langkah >= LANGKAH_KALIBRASI) {
        if (n_kal >= SAMPEL_KALIBRASI / 2) {
          double rata[JUMLAH_SENSOR];
          for (int i = 0; i < JUMLAH_SENSOR; i++) rata[i] = jml[i] / n_kal;
          double lantai = 0.25 * (rata[0] + rata[1] + rata[3] + rata[4]);
          printf("KALIBRASI: sen_kiri2 .. sen_kanan2 = %.1f %.1f %.1f %.1f %.1f\n", rata[0], rata[1], rata[2], rata[3], rata[4]);
          if (fabs(rata[2] - lantai) >= KONTRAS_MIN) {
            hitam = rata[2];
            putih = lantai;
            printf("Nilai HITAM = %.1f, nilai PUTIH = %.1f (garis hitam bernilai %s).\n", hitam, putih, hitam > putih ? "BESAR" : "KECIL");
          } else {
            printf("PERINGATAN: sensor tengah dan sisi nyaris sama. Letakkan robot dengan sensor tengah di atas garis. Memakai nilai cadangan.\n");
          }
        } else {
          printf("PERINGATAN: pembacaan sensor tidak valid saat kalibrasi. Memakai nilai cadangan.\n");
        }
        printf("PERCOBAAN %d: Kp=%.2f Ki=%.2f Kd=%.2f  BASE_SPEED=%.2f\n", PERCOBAAN, KP, KI, KD, BASE_SPEED);
        printf("%-7s %-11s %-5s %-6s %-6s %-6s %-6s %-6s %-6s %-6s %-6s %-6s\n", "t(s)", "mode", "bit", "e", "P", "I", "D", "u", "mot_ki", "mot_ka", "x", "y");
        mode = M_PID;
        t_mulai = t;
        s_aman = s;
      }
      continue;
    }

    /* ---------- normalisasi sensor dan posisi garis ---------- */
    double n[JUMLAH_SENSOR], jumlah = 0.0, momen = 0.0;
    int on[JUMLAH_SENSOR];
    for (int i = 0; i < JUMLAH_SENSOR; i++) {
      double x = (hitam != putih) ? (v[i] - putih) / (hitam - putih) : 0.0;
      if (!nilai_valid(v[i])) x = 0.0;
      if (x < 0.0) x = 0.0;
      if (x > 1.0) x = 1.0;
      n[i] = x;
      on[i] = (x > ON_BATAS);
      jumlah += x;
      momen += x * ypos[i];
    }
    int ada_garis = (jumlah >= SUM_MIN);
    double e = ada_garis ? (momen / jumlah) / (2.0 * JARAK_SENSOR) : e_terakhir; /* -1 .. +1; + = garis di kiri */
    if (ada_garis) {
      e_terakhir = e;
      if (e > 0.25) arah_error_terakhir = +1;
      if (e < -0.25) arah_error_terakhir = -1;
    }
    int semua_on = on[0] && on[2] && on[4];

    double kiri = 0.0, kanan = 0.0, P = 0.0, I = 0.0, D = 0.0, u = 0.0;

    if (!semua_valid && mode != M_SELESAI && mode != M_BERHENTI) {
      printf("PERINGATAN: pembacaan sensor tidak valid -> robot berhenti.\n");
      mode = M_BERHENTI;
    }

    switch (mode) {
      /* =============== PID mengikuti garis =============== */
      case M_PID: {
        if (!ada_garis) {
          hilang_cnt++;
          kiri = 0.5 * (BASE_SPEED); /* garis hilang sesaat: lanjut pelan */
          kanan = kiri;
          if (hilang_cnt >= LANGKAH_HILANG) {
            /* masuk pemulihan */
            int di_zona = (px >= ZONA_X_MIN && px <= ZONA_X_MAX && py >= ZONA_Y_MIN && py <= ZONA_Y_MAX);
            if (!di_zona) jml_keluar_jalur++;
            jml_pemulihan++;
            pemulihan++;
            printf("Garis hilang (x=%.2f y=%.2f)%s -> pemulihan #%d\n", px, py, di_zona ? " di area pemulihan" : "", pemulihan);
            if (pemulihan > PEMULIHAN_MAKS) {
              printf("Pemulihan gagal berulang -> robot berhenti aman.\n");
              mode = M_BERHENTI;
              break;
            }
            s_hilang = s;
            yaw_acc = 0.0;
            integral = 0.0;
            if (fabs(e_terakhir) > 0.55) {
              dir_putar = arah_error_terakhir >= 0 ? +1 : -1;
              mode = M_CARI_SISI;
            } else {
              mode = M_CELAH;
            }
          }
          break;
        }
        hilang_cnt = 0;

        /* persimpangan: dua sensor terluar dan tengah semuanya di atas garis */
        if (semua_on && s_sejak_nav > JARAK_COOLDOWN) semua_on_cnt++;
        else semua_on_cnt = 0;
        if (semua_on_cnt >= 2) {
          semua_on_cnt = 0;
          s_ref = s;
          integral = 0.0;
          mode = M_MAJU_PUSAT;
          printf("Persimpangan terdeteksi pada x=%.2f y=%.2f\n", px, py);
          break;
        }

        /* --- hitung PID --- */
        if (e * e_lalu < 0.0) integral = 0.0; /* error berganti tanda: kosongkan integral */
        integral += e * dt;
        if (integral > I_MAX) integral = I_MAX;
        if (integral < -I_MAX) integral = -I_MAX;
        double d_mentah = (e - e_lalu) / dt;
        d_filt = D_FILTER * d_filt + (1.0 - D_FILTER) * d_mentah;
        e_lalu = e;
        P = KP * e;
        I = KI * integral;
        D = KD * d_filt;
        u = P + I + D;
        double vb = BASE_SPEED * (1.0 - SLOW_FACTOR * fabs(e));
        kiri = vb - u;
        kanan = vb + u;

        /* metrik: osilasi dihitung dari pembalikan tanda error yang berarti */
        if (fabs(e) > 0.15) {
          int tanda = (e > 0) ? 1 : -1;
          if (tanda_lalu != 0 && tanda != tanda_lalu) pembalikan++;
          tanda_lalu = tanda;
        }
        jarak_pid += (ds > 0.0 ? ds : 0.0);
        jml_e2 += e * e;
        n_e++;
        break;
      }

      /* =============== navigasi di persimpangan =============== */
      case M_MAJU_PUSAT: {
        kiri = kanan = PASS_SPEED;
        if (s - s_ref >= JARAK_KE_PUSAT) {
          if (semua_on) {
            /* masih hitam di semua sensor setelah maju: ini kotak finish */
            printf("Kotak finish terdeteksi.\n");
            mode = M_SELESAI;
            t_selesai = t;
            break;
          }
          jml_persimpangan++;
          perintah = (nav_idx < JUMLAH_NAV) ? NAV[nav_idx] : NAV_LURUS;
          nav_idx++;
          printf("Persimpangan ke-%d: perintah navigasi = %s\n", jml_persimpangan, NAMA_NAV[perintah]);
          s_aman = s; /* titik aman = pusat persimpangan terakhir */
          yaw_acc = 0.0;
          jeda = 0;
          if (perintah == NAV_LURUS) {
            mode = M_PID;
            s_sejak_nav = 0.0;
          } else if (perintah == NAV_KIRI || perintah == NAV_KANAN) {
            dir_putar = (perintah == NAV_KIRI) ? +1 : -1;
            mode = M_BELOK;
          } else {
            fase = 0;
            jeda = 0;
            mode = M_MUNDUR_PERINTAH;
          }
        }
        break;
      }

      case M_BELOK: {
        kiri = -dir_putar * PIVOT_SPEED;
        kanan = dir_putar * PIVOT_SPEED;
        double sudut = yaw_acc * dir_putar;
        if ((sudut >= SUDUT_MIN_BELOK && on[2]) || sudut >= SUDUT_MAKS_BELOK) {
          mode = M_PID;
          s_sejak_nav = 0.0;
          integral = 0.0;
          e_lalu = 0.0;
          d_filt = 0.0;
        }
        break;
      }

      case M_MUNDUR_PERINTAH: {
        /* fase 0: berhenti sebentar -> fase 1: mundur lurus -> fase 2: berhenti -> kembali mengikuti garis */
        if (fase == 0) {
          kiri = kanan = 0.0;
          if (++jeda >= 8) {
            fase = 1;
            s_ref = s;
            jeda = 0;
          }
        } else if (fase == 1) {
          kiri = kanan = -REVERSE_SPEED;
          if (s_ref - s >= MUNDUR_PERINTAH || ++jeda > 600) {
            fase = 2;
            jeda = 0;
            printf("Mundur atas perintah selesai (%.2f m).\n", s_ref - s);
          }
        } else {
          kiri = kanan = 0.0;
          if (++jeda >= 8) {
            fase = 0;
            jeda = 0;
            mode = M_PID;
            s_sejak_nav = 1e9; /* persimpangan ini akan ditemui lagi, jadi tanpa cooldown */
            integral = 0.0;
            e_lalu = 0.0;
            d_filt = 0.0;
          }
        }
        break;
      }

      /* =============== pemulihan =============== */
      case M_CARI_SISI: {
        kiri = -dir_putar * PIVOT_SPEED;
        kanan = dir_putar * PIVOT_SPEED;
        if (ada_garis && (on[1] || on[2] || on[3]) && jumlah >= 0.8) {
          printf("Garis ditemukan kembali (putar ke sisi terakhir).\n");
          mode = M_PID;
          integral = 0.0;
          e_lalu = 0.0;
          d_filt = 0.0;
        } else if (yaw_acc * dir_putar >= SUDUT_CARI) {
          mode = M_CARI_BALIK;
        }
        break;
      }

      case M_CARI_BALIK: {
        kiri = dir_putar * PIVOT_SPEED;
        kanan = -dir_putar * PIVOT_SPEED;
        if (yaw_acc * dir_putar <= 0.0) {
          s_hilang = s;
          mode = M_CELAH;
        }
        break;
      }

      case M_CELAH: {
        kiri = kanan = CREEP_SPEED;
        if (ada_garis && jumlah >= 0.8) {
          printf("Garis ditemukan kembali setelah celah (%.2f m).\n", s - s_hilang);
          mode = M_PID;
          integral = 0.0;
          e_lalu = 0.0;
          d_filt = 0.0;
          hilang_cnt = 0;
        } else if (s - s_hilang >= CELAH_MAKS) {
          printf("Garis tidak ditemukan setelah %.2f m -> MUNDUR ke titik aman (%.2f m).\n", s - s_hilang, s - s_aman);
          mode = M_MUNDUR_AMAN;
          jeda = 0;
        }
        break;
      }

      case M_MUNDUR_AMAN: {
        if (s - s_aman > 0.004 && jeda < 600) {
          kiri = kanan = -REVERSE_SPEED;
          jeda++;
        } else {
          printf("Sampai di titik aman. Putar balik.\n");
          yaw_acc = 0.0;
          dir_putar = +1;
          mode = M_PUTAR_BALIK;
        }
        break;
      }

      case M_PUTAR_BALIK: {
        kiri = -dir_putar * PIVOT_SPEED;
        kanan = dir_putar * PIVOT_SPEED;
        double sudut = yaw_acc * dir_putar;
        if ((sudut >= 2.7 && on[2]) || sudut >= 3.5) {
          printf("Putar balik selesai. Kembali mengikuti garis.\n");
          mode = M_PID;
          s_sejak_nav = 0.0;
          integral = 0.0;
          e_lalu = 0.0;
          d_filt = 0.0;
          hilang_cnt = 0;
        }
        break;
      }

      case M_SELESAI:
      case M_BERHENTI:
      default:
        kiri = kanan = 0.0;
        break;
    }

    atur_motor(kiri, kanan);

    /* ---------- log ---------- */
    if ((langkah % 16 == 0) && mode != M_SELESAI && mode != M_BERHENTI)
      printf("%-7.2f %-11s %d%d%d%d%d  %-6.2f %-6.2f %-6.2f %-6.2f %-6.2f %-6.2f %-6.2f %-6.2f %-6.2f\n", t, NAMA_MODE[mode], on[0], on[1], on[2], on[3],
             on[4], e, P, I, D, u, kiri, kanan, px, py);
    if (csv && (langkah % 4 == 0) && mode != M_SELESAI && mode != M_BERHENTI) {
      fprintf(csv, "%.3f,%s,%d%d%d%d%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%d,%.3f,%.3f\n", t, NAMA_MODE[mode], on[0], on[1], on[2], on[3], on[4], e, P, I, D, u,
              kiri, kanan, nav_idx, px, py);
      if (langkah % 100 == 0) fflush(csv);
    }

    /* ---------- ringkasan akhir ---------- */
    if (mode == M_SELESAI || mode == M_BERHENTI) {
      static int dicetak = 0;
      if (!dicetak) {
        dicetak = 1;
        double waktu = (mode == M_SELESAI) ? (t_selesai - t_mulai) : (t - t_mulai);
        double rms = (n_e > 0) ? sqrt(jml_e2 / n_e) : 0.0;
        double per_m = (jarak_pid > 0.0) ? pembalikan / jarak_pid : 0.0;
        const char *kelas = (per_m < 2.0) ? "rendah" : (per_m < 6.0) ? "sedang" : "tinggi";
        printf("\n===== RINGKASAN PERCOBAAN %d =====\n", PERCOBAAN);
        printf("Status          : %s\n", mode == M_SELESAI ? "FINISH tercapai" : "BERHENTI sebelum finish");
        printf("Kp Ki Kd        : %.2f  %.2f  %.2f\n", KP, KI, KD);
        printf("Waktu tempuh    : %.1f detik\n", waktu);
        printf("Keluar jalur    : %d kali (garis hilang di luar area pemulihan)\n", jml_keluar_jalur);
        printf("Pemulihan       : %d kali (termasuk celah dan teluk di area pemulihan)\n", jml_pemulihan);
        printf("Persimpangan    : %d dilewati\n", jml_persimpangan);
        printf("Osilasi         : %d pembalikan arah, %.1f per meter -> %s\n", pembalikan, per_m, kelas);
        printf("RMS error       : %.3f\n", rms);
        printf("==================================\n");
        if (csv) fflush(csv);
      }
    }
  }

  if (csv) fclose(csv);
  wb_robot_cleanup();
  return 0;
}