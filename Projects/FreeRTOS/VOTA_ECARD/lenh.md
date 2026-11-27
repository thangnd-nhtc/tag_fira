# Tổng hợp lệnh Build / DFU / Nạp / Test — VOTA E-CARD (ISP3080 nRF52833)

- **Project:** `d:\DW3_QM33_FW\Projects\FreeRTOS\VOTA_ECARD`
- **Output:** `d:\DW3_QM33_FW\BuildOutput\VOTA_ECARD\FreeRTOS\ISP3080\Release`
- **J-Link SN:** `69653402` *(kiểm tra bằng `nrfjprog --ids` nếu đổi mạch nạp)*
- **GitHub:** https://github.com/thangnd-nhtc/DW3_QM33_FW.git

> **Lưu ý:**
> - Trước khi nạp bằng `nrfjprog`, nhớ **ngắt kết nối JLinkRTTViewer**.
> - Nếu chạy trong **PowerShell** mà lệnh bắt đầu bằng đường dẫn trong ngoặc kép `"..."`, hãy thêm dấu `&` ở đầu (ví dụ: `& "C:\Users\Admin\.nrfutil\bin\nrfutil.exe" ...`).
> - Trong **CMD (`cmd.exe`)** thì bỏ dấu `&` ở đầu.

---

## 1. Build Firmware (CMake + Ninja)

### 1.1. Build nhanh (sau mỗi lần sửa code)

```powershell
cmake --build d:\DW3_QM33_FW\BuildOutput\VOTA_ECARD\FreeRTOS\ISP3080\Release
```

### 1.2. Clean & Build lại toàn bộ

```powershell
cmake --build d:\DW3_QM33_FW\BuildOutput\VOTA_ECARD\FreeRTOS\ISP3080\Release --clean-first
```

### 1.3. Configure CMake từ đầu *(chỉ cần nếu xóa thư mục `BuildOutput`)*

```cmd
cmake -G Ninja -S d:\DW3_QM33_FW\Projects\FreeRTOS\VOTA_ECARD\DWM3001CDK -B d:\DW3_QM33_FW\BuildOutput\VOTA_ECARD\FreeRTOS\ISP3080\Release -DCMAKE_BUILD_TYPE=Release -DPROJECT_BASE=d:/DW3_QM33_FW -DPROJECT_COMMON=d:/DW3_QM33_FW/Projects/FreeRTOS/VOTA_ECARD/Common -DCOMMON_PATH=d:/DW3_QM33_FW/Projects/Common/cmakefiles -DLIBS_PATH=Libs -DMY_TARGET_SCRIPT=d:/DW3_QM33_FW/Projects/FreeRTOS/VOTA_ECARD/DWM3001CDK/project_VOTA_ECARD.cmake
cmake --build d:\DW3_QM33_FW\BuildOutput\VOTA_ECARD\FreeRTOS\ISP3080\Release
```

**Output tạo ra sau khi build:**
- `DWM3001CDK-VOTA_ECARD-FreeRTOS.hex` — SoftDevice S140 + App (nạp debug nhanh).
- `DWM3001CDK-VOTA_ECARD-FreeRTOS-app_only.hex` — Chỉ App từ `0x27000` (dùng cho DFU / `nrfutil`).

---

## 2. Tạo `settings.hex` & gộp file FULL (SoftDevice + App + Bootloader + Settings)

### 2.1. Tạo `settings.hex` (từ file `-app_only.hex`)

**CMD:**
```cmd
"C:\Users\Admin\.nrfutil\bin\nrfutil.exe" settings generate --family NRF52 --application "d:\DW3_QM33_FW\BuildOutput\VOTA_ECARD\FreeRTOS\ISP3080\Release\DWM3001CDK-VOTA_ECARD-FreeRTOS-app_only.hex" --application-version 8 --bootloader-version 1 --bl-settings-version 2 "d:\DW3_QM33_FW\BuildOutput\VOTA_ECARD\FreeRTOS\ISP3080\Release\settings.hex"
```

**PowerShell:**
```powershell
& "C:\Users\Admin\.nrfutil\bin\nrfutil.exe" settings generate --family NRF52 --application "d:\DW3_QM33_FW\BuildOutput\VOTA_ECARD\FreeRTOS\ISP3080\Release\DWM3001CDK-VOTA_ECARD-FreeRTOS-app_only.hex" --application-version 8 --bootloader-version 1 --bl-settings-version 2 "d:\DW3_QM33_FW\BuildOutput\VOTA_ECARD\FreeRTOS\ISP3080\Release\settings.hex"
```

### 2.2. Gộp 4 file thành `VOTA_ECARD_FULL.hex` *(chạy được trên cả CMD & PowerShell)*

```powershell
mergehex -m "d:\DW3_QM33_FW\SDK_BSP\Nordic\SDK_17_1_0\components\softdevice\s140\hex\s140_nrf52_7.2.0_softdevice.hex" "d:\DW3_QM33_FW\BuildOutput\VOTA_ECARD\FreeRTOS\ISP3080\Release\DWM3001CDK-VOTA_ECARD-FreeRTOS-app_only.hex" "d:\DW3_QM33_FW\SDK_BSP\Nordic\SDK_17_1_0\examples\dfu\secure_bootloader\pca10100_s140_ble\ses\Output\Release\Exe\secure_bootloader_ble_s140_pca10100.hex" -o "d:\DW3_QM33_FW\BuildOutput\VOTA_ECARD\FreeRTOS\ISP3080\Release\temp_sd_app_bl.hex"

mergehex -m "d:\DW3_QM33_FW\BuildOutput\VOTA_ECARD\FreeRTOS\ISP3080\Release\temp_sd_app_bl.hex" "d:\DW3_QM33_FW\BuildOutput\VOTA_ECARD\FreeRTOS\ISP3080\Release\settings.hex" -o "d:\DW3_QM33_FW\BuildOutput\VOTA_ECARD\FreeRTOS\ISP3080\Release\VOTA_ECARD_FULL.hex"
```

---

## 3. Tạo gói OTA DFU (`.zip`) để nạp qua BLE

> - Khóa ký `private.pem` nằm tại: `d:\DW3_QM33_FW\SDK_BSP\Nordic\SDK_17_1_0\examples\dfu\secure_bootloader\pca10100_s140_ble\ses\private.pem`
> - **Quy ước cố định `--application-version 8`:** Cả `settings.hex` và gói DFU `.zip` đều cố định ở version `8`. Do Bootloader đang bật `NRF_DFU_APP_ACCEPT_SAME_VERSION = 1` (trong `sdk_config.h`), mọi Tag đang ở `v1..v8` đều nhận gói `v8` bình thường và có thể nạp đè qua lại không cần tăng version mỗi lần build (tránh lỗi anti-downgrade khi OTA mà không phải sửa Bootloader). Không tăng vượt quá `8` trừ khi muốn khóa không cho nạp lại các bản `v8`.

**CMD:**
```cmd
"C:\Users\Admin\.nrfutil\bin\nrfutil.exe" pkg generate --hw-version 52 --sd-req 0x0100 --application "d:\DW3_QM33_FW\BuildOutput\VOTA_ECARD\FreeRTOS\ISP3080\Release\DWM3001CDK-VOTA_ECARD-FreeRTOS-app_only.hex" --application-version 8 --key-file "d:\DW3_QM33_FW\SDK_BSP\Nordic\SDK_17_1_0\examples\dfu\secure_bootloader\pca10100_s140_ble\ses\private.pem" "d:\DW3_QM33_FW\BuildOutput\VOTA_ECARD\FreeRTOS\ISP3080\Release\VOTA_ECARD_dfu_package.zip"
```

**PowerShell:**
```powershell
& "C:\Users\Admin\.nrfutil\bin\nrfutil.exe" pkg generate --hw-version 52 --sd-req 0x0100 --application "d:\DW3_QM33_FW\BuildOutput\VOTA_ECARD\FreeRTOS\ISP3080\Release\DWM3001CDK-VOTA_ECARD-FreeRTOS-app_only.hex" --application-version 8 --key-file "d:\DW3_QM33_FW\SDK_BSP\Nordic\SDK_17_1_0\examples\dfu\secure_bootloader\pca10100_s140_ble\ses\private.pem" "d:\DW3_QM33_FW\BuildOutput\VOTA_ECARD\FreeRTOS\ISP3080\Release\VOTA_ECARD_dfu_package.zip"
```

---

## 4. Nạp xuống Tag bằng `nrfjprog` *(CMD & PowerShell đều chạy được)*

### 4.1. Kiểm tra danh sách J-Link đang cắm

```powershell
nrfjprog --ids
```

### 4.2. Nạp FULL cho mạch mới tinh

> **Cảnh báo:** `--eraseall` sẽ xóa ID cũ ở `0x76000`.

```powershell
nrfjprog -s 69653402 --eraseall
nrfjprog -s 69653402 --program "d:\DW3_QM33_FW\BuildOutput\VOTA_ECARD\FreeRTOS\ISP3080\Release\VOTA_ECARD_FULL.hex" --verify --reset
```

### 4.3. Nạp cập nhật App + Settings giữ nguyên ID cũ ở `0x76000` *(mạch đã có Bootloader)*

```powershell
nrfjprog -s 69653402 --program "d:\DW3_QM33_FW\BuildOutput\VOTA_ECARD\FreeRTOS\ISP3080\Release\DWM3001CDK-VOTA_ECARD-FreeRTOS-app_only.hex" --sectorerase --verify
nrfjprog -s 69653402 --program "d:\DW3_QM33_FW\BuildOutput\VOTA_ECARD\FreeRTOS\ISP3080\Release\settings.hex" --sectorerase --verify --reset
```

### 4.4. Nạp debug nhanh *(không dùng Bootloader, giữ nguyên ID ở `0x76000`)*

```powershell
nrfjprog -s 69653402 --program "d:\DW3_QM33_FW\BuildOutput\VOTA_ECARD\FreeRTOS\ISP3080\Release\DWM3001CDK-VOTA_ECARD-FreeRTOS.hex" --sectorerase --verify --reset
```

---

## 5. Test kích `STATE_FIRA` (FiRa 2.0 3D AoA) & `STATE_TWR` (SS-TWR cũ)

### 5.1. Mở 3D AoA Viewer với Base C (`COM408`)

```powershell
d:\QM35\qm35-sdk\Samples\Python\UWB-Qorvo-Tools\.venv\Scripts\python.exe "C:\Users\Admin\.gemini\antigravity-ide\brain\d1321677-3a9c-4ec8-8911-046d880e9406\scratch\aoa_3d_viewer.py" --base-port COM408 --standalone-tag
```

### 5.2. Phát BLE iBeacon `BCN_STATE_FIRA` (`0x20 0x09`) từ PC trong 60 giây *(FiRa 2.0 + UL-TDoA TDM)*

```powershell
d:\QM35\qm35-sdk\Samples\Python\UWB-Qorvo-Tools\.venv\Scripts\python.exe "C:\Users\Admin\.gemini\antigravity-ide\brain\d1321677-3a9c-4ec8-8911-046d880e9406\scratch\send_ibeacon_fira.py" -t 60
```

### 5.3. Phát BLE iBeacon `BCN_STATE_TWR` (`0x20 0x05`) từ PC trong 60 giây *(SS-TWR cũ WAVE/VEWA)*

```powershell
d:\QM35\qm35-sdk\Samples\Python\UWB-Qorvo-Tools\.venv\Scripts\python.exe "C:\Users\Admin\.gemini\antigravity-ide\brain\d1321677-3a9c-4ec8-8911-046d880e9406\scratch\send_ibeacon_twr.py" -t 60
```

---

## 6. Git nhanh *(tại `d:\DW3_QM33_FW`)*

```powershell
git -C d:\DW3_QM33_FW status
git -C d:\DW3_QM33_FW add .
git -C d:\DW3_QM33_FW commit -m "Cap nhat firmware VOTA_ECARD"
git -C d:\DW3_QM33_FW push origin main
```

---

## 7. Bản đồ Flash 512 KB (nRF52833)

| Địa chỉ Flash | Kích thước | Thành phần |
|---|---:|---|
| `0x00000000 - 0x00027000` | 156 KB | SoftDevice S140 v7.2.0 |
| `0x00027000 - 0x00074000` | 308 KB | Application *(hiện dùng ~232 KB, còn dư ~76 KB)* |
| `0x00074000 - 0x00075000` | 4 KB | `CALIB_SHA` (Qorvo UWB L1 SHA-256) |
| `0x00075000 - 0x00076000` | 4 KB | `CALIB` (Qorvo UWB L1 calibration) |
| `0x00076000 - 0x00078000` | 8 KB | `VOTA flash_storage` (ID Tag & UWB config — được DFU bảo vệ) |
| `0x00078000 - 0x0007E000` | 24 KB | Nordic Secure BLE Bootloader (`pca10100_s140_ble`) |
| `0x0007E000 - 0x0007F000` | 4 KB | MBR Params page |
| `0x0007F000 - 0x00080000` | 4 KB | Bootloader Settings page (`settings.hex`) |
