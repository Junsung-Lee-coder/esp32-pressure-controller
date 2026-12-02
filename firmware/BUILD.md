# v0.1.52 펌웨어 소스와 빌드 방법

이 디렉터리는 GitHub Release `v0.1.52`에 올린 세 이미지의 빌드 소스입니다.

| 릴리스 파일 | 버전 / 코드 | 소스 디렉터리 | PlatformIO 환경 | SHA-256 |
|---|---|---|---|---|
| `app.bin` (1,790,400 B) | `ESP32-PC-v0.1.52` / 152 | `firmware/main` | `cyd_st7789` | `306edbfd607265939d9f689ea1e01a3544ca79129ebe5f1daf234181cffa254e` |
| `remote-xiao-d3.bin` (730,240 B) | `PC-REMOTE-v0.1.10` / 110 | `firmware/remote` | `xiao_d3` | `4df5d132b9cc4df73e2d6a588adb407c0e66bc39163bd42c7f86c1416127306a` |
| `remote-xiao-c3-d3.bin` (774,160 B) | `PC-REMOTE-C3-v0.1.3` / 3 | `firmware/remote` | `xiao_c3_d3` | `f92f519ce2fd9f5021f7dc2aee71e7e2e4c5278a9b0a46efd9afbd69a2c76ef2` |

파일별 SHA-256과 릴리스 이미지를 만든 빌드 소스와의 대응은 `SOURCE-MANIFEST.json`에 있습니다.

## 고정된 빌드 입력

- PlatformIO Core 6.1.19, Python 3.12. Python 패키지 버전은 `main/tools/build/requirements.lock.txt`에 있습니다.
- 플랫폼 `espressif32 @ 6.12.0`
- `platformio/framework-arduinoespressif32 @ 3.20017.241212+sha.dcc1105b` (Arduino-ESP32 2.0.17, ESP-IDF v4.4.7)
- 툴체인 `toolchain-xtensa-esp32`, `toolchain-xtensa-esp32s3`, `toolchain-riscv32-esp` 모두 `8.4.0+2021r2-patch5` (플랫폼이 정확히 고정)
- `platformio/tool-esptoolpy @ 2.40900.250804`
- 라이브러리: 본체는 `lovyan03/LovyanGFX @ 1.2.32`. 리모컨 환경은 외부 라이브러리를 쓰지 않습니다(`lib_deps =`).
- 레지스트리 패키지의 SHA-256은 `main/tools/build/platformio.lock.txt`에 있습니다.

보드 정의는 플랫폼 기본 보드(`esp32dev`, `seeed_xiao_esp32s3`, `seeed_xiao_esp32c3`)를 쓰고, 파티션 표는 프레임워크의 `min_spiffs.csv`(본체)와 `default.csv`(리모컨)를 씁니다. 별도 보드 파일은 없습니다.

## 본체 SDK 수정분 (`firmware/main/sdk_overlay`, `firmware/main/.tls-closure`)

설치된 SDK 파일은 바꾸지 않습니다. `cyd_st7789` 빌드의 `tools/build/overlay_extra.py`와 `tools/build/tls_extra.py`가 빌드 디렉터리에 별도 라이브러리 사본을 만들어 링커 경로 앞에 둡니다.

- `sdk_overlay/esp_system`: ESP-IDF v4.4.7 `highint_hdl.S`의 수정본, 원본, 패치(`w1-direct-mask.patch`). `sdk_overlay/README.md` 참고.
- `sdk_overlay/tls`, `.tls-closure`: RX 16 KiB / TX 4 KiB mbedTLS 구성으로 만든 `libmbedcrypto.a`, `libmbedtls_2.a`와 그 소스·설정·기록.
- ESP-IDF 라이선스: `sdk_overlay/LICENSE.esp-idf-v4.4.7`

스크립트는 SDK 원본 파일과 이 디렉터리 파일의 SHA-256을 확인하고, 다르면 빌드를 멈춥니다.

## 빌드

출력 디렉터리는 새로 만들 경로여야 합니다.

```
# 본체 (ESP32-PC-v0.1.52)
python firmware/main/tools/build/build_firmware.py --src firmware/main --env cyd_st7789 --out <새 출력 디렉터리>
#   또는: pio run -d firmware/main -e cyd_st7789

# 리모컨 (S3 110, C3 3)
pio run -d firmware/remote -e xiao_d3
pio run -d firmware/remote -e xiao_c3_d3
```

`build_firmware.py`는 소스를 출력 디렉터리 안에 복사해 빌드하고, `firmware.bin`, `firmware.elf`, `firmware.map`, `partitions.bin`과 `BUILD.json`(입력 파일 해시, 명령, 결과 해시)을 남깁니다. 리모컨 결과는 `firmware/remote/.pio/build/<환경>/firmware.bin`입니다.

## 릴리스 빌드 소스와 다른 점

- `firmware/main`은 `app.bin`을 만든 빌드 소스 203개 파일 그대로이며, 다음 6개 파일만 다릅니다.
  - 미리 빌드한 `.tls-closure/libmbedtls_2.a`, `sdk_overlay/tls/libmbedcrypto.a`: 디버그 정보 경로 문자열의 빌드 머신 사용자 이름을 같은 길이 문자열(`user0`)로 바꿨습니다. 파일 크기는 같습니다.
  - `.tls-closure/TLS-CLOSURE.json`, `sdk_overlay/tls/ACCEPTED-CRYPTO.json`, `sdk_overlay/tls/PROVENANCE.json`: 빌드 머신 경로를 `<user>`, `<private-workspace>`로 가렸습니다. 앞의 두 JSON에서는 빌드 스크립트가 확인하는 `private_archive_SHA256` 값만 바뀐 라이브러리 파일의 해시로 바꿨습니다. 그 밖의 해시 기록은 원래 라이브러리 파일 기준입니다.
  - `src/r322_native.h`: `PC_BENCH_PRIVATE_FEED`로만 컴파일되는 시험용 분기의 LAN 주소를 문서용 주소 `192.0.2.1`로 바꿨습니다. 제품 빌드는 이 값을 정의하지 않으며, 줄 수는 같습니다.
  - 각 파일의 원래 해시와 바뀐 해시는 `SOURCE-MANIFEST.json`에 있습니다.
- `firmware/remote`는 두 리모컨 이미지를 만든 빌드 소스에서 이 두 환경이 쓰는 파일만 가져왔습니다. `src/xiao.cpp`, `src/pcboot_rwdt_c3.c`와 헤더, `remote/xiao_remote/src/now_main.cpp`, `lib/pc_remote`가 해당합니다. `tools/build`에는 같은 버전 고정 기록이 있으며, 그 안의 `build_firmware.py`는 본체 환경(`cyd_st7789`) 전용입니다.
  - `platformio.ini`에는 `xiao_d3`, `xiao_c3_d3` 두 환경만 남겼습니다.
  - `xiao_c3_d3`는 `extends` 없이 적었고, 실제 적용되는 옵션은 원래 파일과 같습니다.
- `sdk_overlay/README.md`의 "plain `pio run` does not apply this overlay" 문장은 이전 구성에 대한 설명입니다. 지금 `platformio.ini`의 `cyd_st7789` 환경은 `extra_scripts`로 오버레이를 적용합니다.
