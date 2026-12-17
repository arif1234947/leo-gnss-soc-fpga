# 4 Kanallı GNSS Tabanbant Alıcısı ve Navigasyon SoC

**Xilinx Artix-7 FPGA (Digilent Basys 3)** üzerinde Vivado, Vitis HLS ve MicroBlaze kullanılarak geliştirilmiş 4 kanallı CDMA GNSS sayısal tabanbant alıcısı ve 3B konum çözücü SoC projesi.

## Proje Özeti

Bu projede sinyal yakalama, takip ve konum çözümü adımları donanım-yazılım ortak tasarımı (HW/SW Co-Design) ile gerçeklenmiştir:

* **Verilog RTL Tabanbant Çekirdeği (`AXI4-Lite`):**
  * 100 MHz sistem saatinden 4.096 MHz örnekleme darbesi ve 1 ms epoch zamanlaması üretir.
  * Test amacıyla farklı kod gecikmelerine ve Doppler kaymalarına sahip 4 uydulu dahili CDMA sinyal simülatörü (HIL) içerir.
  * 4 paralel kanalda taşıyıcı NCO, I/Q mikser, Gold kodu (LFSR) üreteci ve Early/Prompt/Late korelatörlerini çalıştırır.
  * Tüm kanalların yarım-chip sayaçlarını tek darbeyle (`meas_tic`) eşzamanlı olarak dondurup işlemciye sunar.
* **MicroBlaze Takip Yazılımı (`C`):**
  * Kayan nokta (`float`) kullanmadan sabit noktalı tam sayı aritmetiğiyle 1 kHz hızında çalışır.
  * 2 boyutlu Kod-Doppler taraması ile uyduları yakalar; DLL ve Costas döngüleriyle kod ve taşıyıcı takibini sürdürür.
* **Konum Çözücü Donanım Hızlandırıcısı (`Vitis HLS C++`):**
  * Kanal gecikme farklarından 4x4 Gauss-Newton yöntemiyle 10 Hz hızında 3 boyutlu konumu `(X, Y, Z)` ve alıcı saat hatasını hesaplar.

## Klasör Yapısı

```text
├── rtl/           # Verilog tabanbant modülleri ve AXI4-Lite IP arayüzü
├── hls/           # Vitis HLS C++ Gauss-Newton konum çözücüsü
├── fw/            # MicroBlaze C yakalama ve takip yazılımı
├── constraints/   # Basys 3 pin ve saat kısıtları (.xdc)
└── docs/          # Donanım test çıktıları
```

## Doğrulama

Tasarım Digilent Basys 3 kartı üzerinde 100 MHz saat frekansında çalıştırılarak doğrulanmıştır. Yakalama, kanal kilitlenmesi ve gerçek zamanlı 3B konum çözümüne ait UART seri port ekran görüntüleri `docs/` klasöründe ektedir.
