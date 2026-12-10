# Test tren PC (khong can ESP32)

Cac file trong `lib/` khong phu thuoc Arduino nen bien dich duoc bang g++ tren PC.

```bash
cd firmware/test/host
make test        # unit test: giao thuc, PID, WT901 parser, BaseController
make sim         # bien dich chuong trinh gia lap ESP32 (cong serial ao + mo hinh dong co)
./sim_esp32      # in ra duong dan cong ao, vi du /dev/pts/5
python3 ../../../tools/base_cli.py --port /dev/pts/5 spin 0.5   # thu giao thuc
```
