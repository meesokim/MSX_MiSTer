# MSX for [MiSTer Board](https://github.com/MiSTer-devel/Main_MiSTer/wiki)

Port of [MSX core version by Kdl](http://gnogni.altervista.org/)

## Features:
- MSX2/Plus/3.
- Sound YM2149(PSG), YM2419(OPLL), SCC.
- Various sound and memory expansions through virtual cartridges.
- Turbo modes for CPU.
- Mouse.
- Joystick.
- Real time clock.
- VHD images HDD.
- SD card support <4GB (SDSC) and >4GB (SDHC/SDXC).
- No longer requires secondary SD card on I/O board v5.x. Supports both SDSC and SDHC cards.

### Installation:
* Copy the [*.rbf](https://github.com/MiSTer-devel/MSX_MISTer/tree/master/releases) file at the root of the SD card.
* Use sdcreate util (you need to start it with Administrator rights) from [Utils](https://github.com/MiSTer-devel/MSX_MiSTer/tree/master/Utils) folder to format and create a basic SD card for MSX core. If you want to make it manually, then make sure OCM-BIOS.DAT is the first file copied to SD card after format! Only FAT16 is supported.

### Notes about SD card:
* Core does not require a secondary SD card located on I/O Board v5.x. You can use VHD images on the main SD card.
* You can use SD cards of any size, but only partitions less than 4GB are supported. It's advised to use sdcreate utility. It will create a 4GB partition if the SD card is bigger than 4GB. 
* The core is kind of picky about the SD card, so it's possible some cards won't work.

### Usage notes:
* In turbo mode, use **F11** to change the speed.
* Core recognizes short reset (warm reset) and long reset (cold reset). Long reset is reset held for more than 2 seconds.
* use supplied (in sdcreate package) file manager **mm** to load various kinds of apps, like ROM and DSK files.
* More advanced BIOSes can be downloaded from [KdL site](http://gnogni.altervista.org/) by sending a request as per instruction on that site.

---

## ZMX Bridge & ZMXDrive Integration

이 포크는 MiSTer MSX 코어에 **ZMX Bridge** 하드웨어 인터페이스, **하드웨어 ROM 직접 실행 로더**, 그리고 **고속 MV2 비디오 + 44.1kHz MP3 오디오 스트리밍** 기능을 통합한 버전입니다.

### 전체 아키텍처

```
+---------------------------+        SPI (EXT_BUS)        +-----------------------------+
|  MSX_MiSTer (FPGA Core)   | <=========================> |   Main_MiSTer (ARM HPS)     |
|  - emsx_top.vhd (Z80/VDP) |  0x68: Bus Poll/Resp        |  - support/msx/zmx_service  |
|  - zmx_bridge.sv          |  0x78-0x7B: ROM SDRAM Load  |    (dlopen plugin loader)   |
|    * 8K-word ROM FIFO     |  0x7C/0x7F: MV2 2x16KB BRAM +-------------+---------------+
|    * 32KB (2x16KB) M10K   |  0x7D/0x7E: 44.1kHz PCM                   |
|    * 8K-word PCM FIFO     |                                           v
+---------------------------+                             +-----------------------------+
                                                          |  zmxdrive.zxm (RPMP2 Plugin)|
                                                          |  - UI Menu / ROM Loader     |
                                                          |  - MV2 Prefetch + minimp3   |
                                                          |  - Audio-paced Lip-sync     |
                                                          +-----------------------------+
```

- **[MSX_MiSTer](https://github.com/meesokim/MSX_MiSTer)**: FPGA 슬롯 브리지(`rtl/peripheral/zmx_bridge.sv`), SDRAM ROM 로더, 32KB MV2 더블 버퍼, 44.1kHz PCM 믹서, MV2 자동 터보 클럭 제어.
- **[Main_MiSTer](https://github.com/meesokim/Main_MiSTer)**: `support/msx/zmx_service.cpp`를 통해 `zmxdrive.zxm` 플러그인을 동적 로드(`dlopen`)하고 고속 SPI 폴링 및 유휴(idle) 프리페치 훅을 제공.
- **[RPMP2](https://github.com/meesokim/RPMP2)**: MiSTer용 공유 라이브러리(`zmxdrive.zxm`) 및 MSX Z80 런처 ROM(`baserom`).

---

### 주요 구현 기능

#### 1. ZMX Bridge 슬롯 인터페이스 (`rtl/peripheral/zmx_bridge.sv`)
- **기본 슬롯 설정**: OSD의 `ZMX Bridge` 옵션(`status[19:18]`) 기본값을 **`Slot 1`**으로 설정 (`Slot 1 / Slot 2 / Disabled`).
- **초저지연 단일 세션 SPI 폴링**: `CMD_ZMX_POLL`(`0x68`) 단일 SPI 트랜잭션 내에서 상태/주소/쓰기 데이터 수신 및 읽기 데이터 응답까지 일괄 처리.
- **안정성 개선**:
  - HPS 버스 타임아웃을 100ms(`2,150,000` clk_sys)로 확장해 간헐적 스파이크 시 `0xFF`(`RST 38h`) 오주입 방지.
  - `S_DONE` 상태에서 `slt_rd_n`/`slt_wr_n` 해제 즉시 `S_IDLE`로 복귀해 연속 메모리 읽기 누락 방지.
  - I/O 인터셉트를 포트 `0x77` 쓰기로 제한해 BIOS 부팅 시 미매핑 포트(`0xBA` 등) 대기 현상 제거.
- **리셋 시 런처 자동 복귀**: OSD/버튼 리셋(`user_reset`) 시 마운트된 게임 ROM(`rom_active1/2`)과 MV2 버퍼를 자동 해제하여 ZMXDrive 메뉴로 복귀.

#### 2. 하드웨어 게임 ROM 전달 및 FPGA 매퍼 직접 실행
- ZMXDrive 메뉴에서 게임을 실행하면 ARM이 실시간으로 카트리지 메모리를 에뮬레이션하는 대신, ROM 데이터를 SPI(`0x78–0x7A`)와 8,192워드 순환 FIFO를 통해 FPGA SDRAM으로 직접 스트리밍합니다.
- 전송 완료 시 FPGA가 약 23ms의 콜드 리셋(`core_reset`)을 발생시키고, 이후 MSX 하드웨어 매퍼(Plain, Generic 8K, ASCII8, ASCII16, Konami/SCC 등)가 0-wait 상태로 게임을 직접 실행합니다.
- `MSX_NV` SRAM 명령(`0x70–0x72`)과의 충돌을 피하기 위해 ROM 제어 명령을 `0x78–0x7B` 대역으로 분리했습니다.

#### 3. MV2 비디오 & 44.1kHz 스테레오 MP3 재생
- **32KB (`2 × 16KB`) M10K BRAM 더블 버퍼링**:
  - `0x8000–0xBFFF` 영역(12KB VRAM 패턴/컬러 + 30바이트 팔레트)을 FPGA 내부 M10K BRAM에서 Z80 0-wait로 제공합니다.
  - 읽기 뱅크(`mv2_rbank`)와 쓰기 뱅크(`mv2_wbank`)를 분리하여, Z80이 현재 뱅크를 MSX RAM(`0xD100`)의 언롤링 256×`OUTI` 루프로 VDP에 복사하는 동안 ARM `idle()` 훅이 다음 프레임 읽기 + `minimp3` 디코딩 + 반대쪽 뱅크 SPI 전송을 병렬 완료합니다.
  - 프레임 전환 시에는 `CMD_ZMX_MV2_SWAP`(`0x7F`)으로 즉시 뱅크만 스왑합니다.
- **MV2 재생 중 자동 10.74MHz 터보 전환**:
  - `zmx_bridge`의 `mv2_buf_active` 신호를 `emsx_top.vhd`(`pZmxMv2Active`)에 연결해 MV2 재생 중에만 Z80 클럭을 `10.74MHz`(`cpucen_10m`, SDRAM 안정성을 위해 `CustomSpeed` 웨이트 유지)로 자동 가속하고, 종료/리셋 시 즉시 기본 클럭으로 복귀합니다.
- **VBlank 동기화 및 키 버퍼 정리**:
  - `copyframe()`에서 `wait_vblank_once()` 직후 팔레트 갱신 및 페이지 전환을 수행해 화면 상단 티어링을 제거했습니다.
  - 재생 종료 시 `ClearKeyBuffer()`를 호출해 정지 키(`ESC`/`Space`)가 메뉴로 남아 재실행되는 문제를 해결했습니다.
- **44.1kHz 하드웨어 PCM FIFO & 증분 오디오 스트리밍**:
  - FPGA 내부 8,192워드(4,096 스테레오 샘플 ≈ 92.8ms) PCM FIFO가 `21.47727MHz / 487 ≈ 44,101.17Hz`로 재생하며 `MSX.sv`에서 기존 MSX 오디오와 포화(saturation) 믹싱됩니다.
  - ARM 측 `mv2_pump_audio()`가 비디오 전송과 독립적으로 `1,024` 샘플 이하 단위로 오디오를 증분 전송(`44102Hz` 드리프트 보정, `2,800~3,500` 샘플 쿠션 유지)하여 FIFO 오버플로우/언더플로우를 방지하고, 디코딩 오디오 큐가 100ms 이상 앞서면 비디오를 오디오 속도에 맞춰 립싱크합니다.

#### 4. 플러그인 분리 및 저장소 우선순위
- `Main_MiSTer`는 `/media/fat/zmxdrive.zxm` (또는 `/media/fat/msx/`, `/media/fat/games/MSX/`)에서 플러그인을 런타임 로드합니다.
- ROM/MV2 디렉토리는 **USB 저장소(`/media/usb0`~`/media/usb5` 하위의 `games/MSX`, `MSX`, `roms`)**를 최우선 탐색하며, 없을 경우 SD 카드(`/media/fat/...`)로 폴백합니다.

---

### SPI 명령 프로토콜 (`zmx_bridge.sv` ↔ `zmx_service.cpp`)

| Command | ID | 설명 |
| :--- | :---: | :--- |
| `CMD_ZMX_POLL` | `0x68` | 단일 세션 상태/주소 조회 및 읽기·쓰기 완료 핸드셰이크 (`0xA5` 매직 포함) |
| `CMD_ZMX_ADDR` | `0x69` | (레거시) 요청 주소 읽기 |
| `CMD_ZMX_RESP` | `0x6A` | (레거시) 읽기 데이터 응답 |
| `CMD_ZMX_ROM_START` | `0x78` | 하드웨어 ROM 전송 시작 (대상 슬롯 & 매퍼 ID 설정, CPU 정지) |
| `CMD_ZMX_ROM_DATA` | `0x79` | 16비트 ROM 데이터 FIFO 스트리밍 |
| `CMD_ZMX_ROM_END` | `0x7A` | ROM 전송 완료, 슬롯 활성화 및 콜드 리셋 트리거 |
| `CMD_ZMX_ROM_UNMOUNT` | `0x7B` | 하드웨어 ROM 언마운트 및 ZMXDrive 복귀 |
| `CMD_ZMX_MV2_FRAME` | `0x7C` | MV2 12,320바이트(VRAM+팔레트)를 지정 `mv2_wbank`(0/1)에 스트리밍 |
| `CMD_ZMX_MV2_AUDIO` | `0x7D` | 16비트 스테레오 44.1kHz PCM 오디오 청크 전송 |
| `CMD_ZMX_MV2_STOP` | `0x7E` | MV2 재생 종료 (`mv2_buf_active`, `pcm_fifo` 초기화 및 기본 클럭 복귀) |
| `CMD_ZMX_MV2_SWAP` | `0x7F` | Z80 읽기 뱅크(`mv2_rbank`) 즉시 전환 |

---

### 빌드 방법

1. **FPGA 코어 (`MSX_MiSTer`, Quartus Prime Lite 17.0)**:
   ```bash
   quartus_sh --flow compile MSX.qpf
   quartus_cpf -c -o bitstream_compression=on output_files/MSX.sof output_files/MSX_$(date +%Y%m%d).rbf
   ```
2. **Main_MiSTer**:
   ```bash
   PATH=/path/to/gcc-arm-10.2-2020.11-x86_64-arm-none-linux-gnueabihf/bin:$PATH make -C Main_MiSTer -j4
   ```
3. **ZMXDrive 플러그인 (`RPMP2`)**:
   > **주의**: `baserom`의 `baserom16.b` 생성과 `zmxdrive.cc` 컴파일 간 경쟁을 피하기 위해 `-j` 없이 순차 빌드하세요.
   ```bash
   rm -f RPMP2/zmx/mister/zmxdrive.o
   make -C RPMP2/zmx TARGET_OS=MISTER
   ```

---

### MiSTer 배포 방법

`MiSTer` 실행 파일은 프로세스 종료 후 복사해야 합니다:

```bash
ssh root@<MISTER_IP> "killall -9 MiSTer"
scp MSX_MiSTer/output_files/MSX_20261215.rbf root@<MISTER_IP>:/media/fat/_Computer/MSX_20261215.rbf
scp Main_MiSTer/bin/MiSTer root@<MISTER_IP>:/media/fat/MiSTer
scp RPMP2/zmx/zmxdrive.zxm root@<MISTER_IP>:/media/fat/zmxdrive.zxm
ssh root@<MISTER_IP> "sync && reboot"
```

---

### 진단 및 성능 로그

MiSTer에서 SSH로 아래 로그를 확인할 수 있습니다:
- `/tmp/zmx_status.log`: ZMX Bridge 활성화 상태, SPI 매직(`0xA5`) 링크 상태, 총 폴링/트랜잭션 수, 최근 버스 접근 이력.
- `/tmp/zmx_mv2_perf.log`: MV2 재생 중 30프레임 단위 평균 `fps`, `frame_ms`, `read_ms`, `mp3_ms`, `spi_ms`, `wait_ms`, `pcm_samp`, `fallback` 횟수.
