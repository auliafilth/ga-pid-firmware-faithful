# Panduan menjalankan eksperimen otomatis di PC Windows

Satu program, `run_experiment.py`, menjalankan seluruh eksperimen dan analisisnya:

| Tahap | Apa yang terjadi | Perlu tangan manusia? | Durasi kira-kira |
|---|---|---|---|
| 1 preflight | cek Python, port Arduino, arduino-cli, konfigurasi | ya, cek kabel & suplai 12 V | 1 menit |
| 2 ident | upload `motor_ident.ino`, staircase PWM open-loop, 3 beban × 3 ulangan | ya, pasang roda saat diminta | 5 menit |
| 3 fit | fit model PWM→RPM tiap beban + gambar | tidak | < 1 menit |
| 4 tune | GA single & multi, 20 seed masing-masing | tidak | 2–5 menit |
| 5 test | upload `pid_speed.ino`, 4 set gain × 3 beban × 5 ulangan, urutan diacak | ya, ganti roda per beban | ± 25 menit |
| 6 change | uji perubahan beban saat motor berputar, 4 set gain × 5 ulangan | ya, beri beban saat ada aba-aba | ± 10 menit |
| 7 analyze | metrik, statistik, cek prediksi, gambar, tabel LaTeX, `REPORT.md` | tidak | < 1 menit |

Semua hasil satu kampanye disimpan di `campaigns\<nama>\` dan **tidak pernah menimpa** kampanye lain.

---

## A. Persiapan (sekali saja)

1. **Install Python 3.12** dari https://www.python.org/downloads/windows/
   Saat instalasi, **centang "Add python.exe to PATH"**, lalu klik *Install Now*.
2. **Install Arduino IDE 2** dari https://www.arduino.cc/en/software (untuk driver USB Arduino/CH340).
3. *(Opsional tapi disarankan)* **Install arduino-cli**, supaya program bisa meng-upload sketch sendiri:
   1. Buka PowerShell, jalankan: `winget install ArduinoSA.CLI`
   2. Tutup dan buka lagi PowerShell, lalu jalankan:
      ```powershell
      arduino-cli core update-index
      arduino-cli core install arduino:avr
      ```
   Kalau arduino-cli tidak dipasang, program akan **meminta Anda upload sketch lewat Arduino IDE** pada saat yang tepat.
4. **Ekstrak** `GA_PID_reproducibility_package.zip`, misalnya ke `C:\gapid_repro`.
5. **Double-click `setup_windows.bat`.** Ini membuat lingkungan Python (`.venv`) dan menginstal paket. Di akhir harus muncul `SELFTEST PASSED`.
6. Buka `config\plant_config.yaml` dengan Notepad, lalu periksa:
   - `loads:` massa (kg) dan jari-jari (m) roda **yang ditimbang/diukur**, dan `shape: disc` untuk roda pejal.
   - `gear_ratio:` sesuai label gearbox (sketch memakai 4.4; ubah juga `#define GEAR_RATIO` di kedua sketch kalau berbeda).
   - `supply_voltage:` tegangan suplai yang terukur.

## B. Latihan tanpa hardware (simulasi, ± 2–5 menit)

**Double-click `run_simulation.bat`.**

Program memakai motor virtual dan menjalankan ketujuh tahap persis seperti aslinya, tanpa berhenti untuk bertanya. Setelah selesai, buka folder `campaigns\SIM_<tanggal>\` dan lihat:

- `REPORT.md`: ringkasan lengkap (bisa dibuka di VS Code, lalu tekan `Ctrl+Shift+V` untuk tampilan rapi),
- `figures\`: gambar PNG 600 dpi dan PDF,
- `tables\`: tabel LaTeX.

> Angka dari simulasi **bukan data penelitian**. REPORT.md-nya diberi tanda "SIMULATION REHEARSAL".

## C. Eksperimen sungguhan

1. Hubungkan Arduino ke PC lewat USB, nyalakan suplai 12 V, dan pastikan poros motor bebas berputar.
2. **Tutup Serial Monitor/Plotter Arduino IDE** (port hanya bisa dipakai satu program).
3. **Double-click `run_hardware.bat`.**
   - Program menampilkan daftar port, misalnya `COM5 - USB-SERIAL CH340`. Ketik `COM5` lalu tekan Enter.
   - Atau jalankan dari PowerShell: `.\run_hardware.bat COM5`
4. Ikuti instruksi di layar. Program **berhenti dan menunggu Enter** setiap kali Anda perlu:
   - meng-upload sketch (kalau arduino-cli tidak ada),
   - memasang/melepas roda 100 g atau 300 g,
   - bersiap untuk uji perubahan beban.
5. **Uji perubahan beban (tahap 6):** mulai tanpa beban. Selama run 6 detik, program menampilkan
   `... get ready: load step 1 in 2 s`, lalu `>>> ADD LOAD 1 NOW <<<` (pada t = 2 s) dan `>>> ADD LOAD 2 NOW <<<` (pada t = 4 s).
   Saat aba-aba muncul, berikan beban dengan cara yang sama seperti di skripsi. Waktu aba-aba dicatat di log sebagai `mark`.
   Waktunya bisa diubah, misalnya `--change-times 1.5 3.5`.
6. Setelah selesai, hasil ada di `campaigns\HW_<tanggal_jam>\`. Karena `run_hardware.bat` memakai `--copy-to-paper`, tabel dan gambar juga disalin ke folder `paper\`.

### Kalau terputus (listrik, kabel lepas, Ctrl+C)

Data run yang sudah selesai tidak hilang. Lanjutkan dengan (nama kampanye tercetak di layar dan di nama folder):

```powershell
cd C:\gapid_repro
.\.venv\Scripts\Activate.ps1
python run_experiment.py --port COM5 --resume HW_20261215_0930
```

Program melewati tahap dan run yang sudah selesai, lalu melanjutkan dari titik berhenti.

### Perintah berguna lainnya

```powershell
# hanya analisis ulang (misalnya setelah mengubah definisi metrik)
.\analyze_only.bat HW_20261215_0930

# hanya satu tahap tertentu
python run_experiment.py --port COM5 --resume HW_20261215_0930 --only test

# ulangan lebih banyak / seed lebih banyak
python run_experiment.py --port COM5 --repeats 8 --seeds 30

# menambahkan set gain sendiri ke pengujian
python run_experiment.py --port COM5 --extra-gains ZN:2.1,1.2,0.01

# lewati tahap tertentu (misalnya identifikasi sudah ada di kampanye ini)
python run_experiment.py --port COM5 --resume HW_20261215_0930 --skip ident fit

# semua opsi
python run_experiment.py --help
```

## D. Apa saja yang dihasilkan

```
campaigns\HW_20261215_0930\
  REPORT.md                  ringkasan: model, GA, hasil hardware, statistik, cek prediksi, gambar
  campaign.log               catatan waktu setiap langkah (termasuk instruksi operator)
  campaign_state.json        progres (untuk --resume)
  config_used.yaml           salinan konfigurasi + model hasil identifikasi kampanye ini
  gain_registry.json         semua hasil GA (setiap seed) + CAMP-SINGLE / CAMP-MULTI terbaik
  data\                      log mentah: ident_<beban>_rN.csv, pid_<beban>_<gain>_rN.csv, pid_change_...
  results\                   run_metrics.csv, statistics.csv, prediction_check.csv, convergence_*.csv
  figures\                   identification_*.png, fig_hw_steps, fig_hw_metrics, fig_pred_vs_hw, fig_hw_loadchange
  tables\                    tab_ident, tab_ga, tab_hardware, tab_loadchange, tab_stats, tab_predcheck (.tex)
```

**Analisis yang dilakukan otomatis:**

- Metrik per run: rise time 10–90 %, settling time 2 %, overshoot, e_ss, ITAE. Definisinya sama dengan di paper dan identik untuk simulasi maupun hardware.
- Rata-rata ± SD per (beban, set gain).
- Statistik: Kruskal–Wallis antar set gain per beban, lalu uji Mann–Whitney U (eksak, dua sisi, koreksi Holm) antara CAMP-MULTI dan setiap set lain, dengan effect size Cliff's δ. Dengan n = 5 per kelompok, p terkecil yang mungkin adalah 0,008. Itu sebabnya `--repeats` jangan kurang dari 5.
- Cek prediksi: membandingkan simulator firmware-faithful dan model kontinu skripsi dengan hasil terukur (mean absolute error overshoot dan ITAE). Ini bahan bagian 5.2 dan 5.5 di paper.

## E. Memasukkan hasil ke paper (Overleaf)

1. Upload isi `campaigns\HW_...\tables\` ke folder `tables/` di Overleaf, dan `figures\fig_hw_*.png` ke folder `figures/`.
2. Di `main.tex` bagian 5.5, ganti teks merah `\pending{...}` dengan
   `\input{tables/tab_hardware.tex}`, `\input{tables/tab_stats.tex}`, dan gambar `figures/fig_hw_steps.png`.
3. Perbarui angka di Abstract dan Conclusion sesuai `REPORT.md`.

## F. Masalah umum

| Gejala | Penyebab & solusi |
|---|---|
| `could not open port 'COM5'` | Serial Monitor Arduino IDE masih terbuka, atau port salah. Tutup IDE, cek `python log_serial.py --list`. |
| `board answered 'nothing'` | Sketch belum ter-upload, atau baud rate bukan 115200. Upload ulang sketch yang diminta. |
| `no samples received` | Encoder tidak terbaca: cek kabel channel B ke pin D2, GND bersama, suplai encoder 5 V. |
| Fit identifikasi < 80 % | Encoder berisik atau motor tersendat; cek mur roda dan kabel, lalu ulangi `--only ident fit`. |
| `Activate.ps1 cannot be loaded` | Jalankan sekali: `Set-ExecutionPolicy -Scope CurrentUser RemoteSigned`, jawab `Y`. |
| arduino-cli upload gagal | Program akan meminta upload manual; atau cek `arduino-cli board list` untuk port dan FQBN. |
