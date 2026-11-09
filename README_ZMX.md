# MiSTer FPGA ↔ ZMXDRIVE 하이브리드 카트리지 슬롯 브리지

이 문서는 **MiSTer FPGA MSX 코어(Cyclone V RTL)**와 **Main_MiSTer (ARM Cortex-A9 Linux)**, 그리고 **RPMP2 프로젝트의 가상 드라이브/슬롯 에뮬레이션 엔진(`libzmxdrive.a`)**을 실시간으로 인터페이스하는 **하이브리드 카트리지 슬롯 브리지**의 전체 아키텍처, 동작 원리, 프로토콜 및 사용자 가이드를 상세히 기술합니다.

---

## 1. 개요 (Overview)

MSX의 메인 하드웨어(Z80/R800 CPU, V9958 VDP, PSG, OPLL 등)는 **Cyclone V FPGA의 고속 하드웨어 로직**으로 정확하게 구동하고,
카트리지 슬롯(Slot 1 또는 Slot 2)의 실시간 메모리/IO 읽기·쓰기 트랜잭션은 **ARM HPS(리눅스) 상의 ZMXDRIVE 엔진**으로 브리징하여 가상 메가롬, 가상 디스크(DSK), MP3 오디오 스트리밍을 실시간으로 처리합니다.

---

## 2. 전체 시스템 아키텍처

```
+------------------------------------------------------------------------------------+
|  Cyclone V SoC (DE10-Nano / MiSTer)                                                |
|                                                                                    |
|  [ ARM Cortex-A9 (HPS - Linux) ]                                                   |
|    │                                                                               |
|    ├─ Main_MiSTer 메인 프로세스                                                    |
|    │    │                                                                          |
|    │    └─ zmx_service.cpp (실시간 I/O 서비스)                                     |
|    │         ├─ user_io_status_get("OIJ") 실시간 OSD 감지                          |
|    │         └─ libzmxdrive.a (C++ 가상 하드웨어 엔진)                             |
|    │              - msxread(cmd, addr)                                             |
|    │              - msxwrite(cmd, addr, val)                                       |
|    │              - SubSlotManager / RPMPROM16 / FATFS                             |
|    │                                                                               |
|    └─ SPI 통신 (EnableIO, spi_uio_cmd_cont, spi_w, DisableIO)                      |
|         │                                                                          |
|  [ FPGA Fabric (MSX Core) ]                                                        |
|         ▼                                                                          |
|    ┌────────────────────────────────────────────────────────┐                      |
|    │ sys/hps_io.sv (EXT_BUS SPI 인터페이스)                │                      |
|    └───────────────────────────┬────────────────────────────┘                      |
|                                │ EXT_BUS [35:0]                                    |
|    ┌───────────────────────────▼────────────────────────────┐                      |
|    │ rtl/peripheral/zmx_bridge.sv                           │                      |
|    │  - FSM: S_IDLE -> S_WAIT_HPS -> S_DONE                 │                      |
|    │  - CPU WAIT 제어 (cpu_wait_n, ~93us 세이프티 타임아웃) │                      |
|    │  - Slot 1 / Slot 2 커맨드 분기                         │                      |
|    └───────────────────────────┬────────────────────────────┘                      |
|                                │ slt_cs, slt_merq_n, cpu_wait_n, slt_rdata         |
|    ┌───────────────────────────▼────────────────────────────┐                      |
|    │ rtl/emsx_top.vhd (MSX 시스템 RTL)                      │                      |
|    │  - Page 1 & 2 엄격 게이팅 (0x4000 ~ 0xBFFF)            │                      |
|    │  - Page 0 (BIOS), Page 3 (RAM / Stack / 0xFFFF) 보호   │                      |
|    │  - T80pa (Z80 CPU WAIT_n 인터페이스)                  │                      |
|    └────────────────────────────────────────────────────────┘                      |
+------------------------------------------------------------------------------------+
```

---

## 3. 메모리 맵 및 페이지 게이팅 아키텍처

MSX는 64KB의 CPU 주소 공간을 4개의 16KB 페이지(Page 0~3)로 분할하여 관리합니다:

| 페이지 | 주소 범위 | 표준 역할 | ZMX 브리지 동작 |
| :---: | :---: | :--- | :--- |
| **Page 0** | `0x0000 ~ 0x3FFF` | **Main BIOS / 부팅 ROM** | **ZMX 개입 안 함 (보호)** |
| **Page 1** | `0x4000 ~ 0x7FFF` | **카트리지 슬롯 1/2 ROM** | **ZMX Bridge 활성화 (`slt_cs = 1`)** |
| **Page 2** | `0x8000 ~ 0xBFFF` | **카트리지 슬롯 1/2 ROM** | **ZMX Bridge 활성화 (`slt_cs = 1`)** |
| **Page 3** | `0xC000 ~ 0xFFFF` | **Main RAM, CPU 스택, `0xFFFF` 레지스터** | **ZMX 개입 안 함 (보호)** |

### ⚠️ 핵심 보호 메커니즘 (`emsx_top.vhd`)
카트리지 슬롯 칩셀렉트(`pZmxSltCs`)와 데이터 멀티플렉서(`cpu_di`)에 **Page 1 및 Page 2 게이팅**을 적용하여 부팅 프리즈를 원천 방지합니다:
```vhdl
-- ZMX Slot bus output connections (Only active on Page 1 & 2: 0x4000-0xBFFF)
pZmxSltCs <= (w_prislt_dec(1) and (w_page_dec(1) or w_page_dec(2))) when (pZmxSlotSel = '0') else
             (w_prislt_dec(2) and (w_page_dec(1) or w_page_dec(2)));

cpu_di    <= pZmxSltRDat when (pZmxSltRDatEn = '1' and (w_page_dec(1) = '1' or w_page_dec(2) = '1')) else ...
```
- **Page 0 (BIOS)**: 부팅 코드가 0ns 지연으로 완벽하게 실행됩니다.
- **Page 3 (Stack & Subslot)**: CPU 스택(PUSH/POP/RET) 조작 및 확장 슬롯 레지스터(`0xFFFF`) 접근 시 ZMX가 개입하지 않아 스택 파괴로 인한 시스템 다운을 차단합니다.

---

## 4. OSD 설정 및 슬롯 선택 (Slot 1 / Slot 2)

MiSTer OSD 메뉴(`F12`)에서 ZMX 브리지의 동작 모드를 자유롭게 지정할 수 있습니다:

```
"OIJ,ZMX Bridge,Disabled,Slot 1,Slot 2;"
```

- **`Disabled` (`2'b00`)**:
  - `enable = 0`으로 유지되어 ZMX 브리지가 완전히 격리되며, 오리지널 순수 MSX 코어로 구동됩니다.
- **`Slot 1` (`2'b01`)**:
  - ZMXDRIVE가 슬롯 1 확장 롬팩으로 매핑됩니다.
  - 전송 커맨드: `RD_SLTSL1 (0x00)` / `WR_SLTSL1 (0x01)`
  - *권장*: OSD의 `Slot 1` 설정을 `Empty`로 두십시오.
- **`Slot 2` (`2'b10`)**:
  - ZMXDRIVE가 슬롯 2 확장 롬팩으로 매핑됩니다.
  - 전송 커맨드: `RD_SLTSL2 (0x10)` / `WR_SLTSL2 (0x11)`
  - *권장*: OSD의 `Slot 2` 설정을 `Empty`로 두십시오. (슬롯 1에는 일반 게임 ROM 실행 가능)

---

## 5. 하이브리드 통신 및 고속 롬 핸드오프 아키텍처

### 5.1 아키텍처 개요: 런처(I/O 브리지) + 게임(FPGA 직접 하드웨어 실행)
기존의 모든 메모리 사이클마다 CPU WAIT를 걸어 SPI로 데이터를 읽고 쓰던 방식은 SPI 라운드트립 지연시간으로 인해 실제 게임 플레이 시 심각한 병목이 발생했습니다.
이를 해결하기 위해 **이원화된 고속 하이브리드 아키텍처**를 적용했습니다:

1. **런처 및 메뉴 탐색 단계**:
   - `zmx_bridge`가 가상 슬롯 I/O 및 메뉴 메모리 사이클을 SPI를 통해 ARM HPS(`zmxdrive.zxl`)와 실시간 인터페이스합니다.
2. **게임 롬 실행 명령 시**:
   - `zmxdrive`의 `RPMPROM16` 런처가 선택된 롬 파일을 읽고 매퍼 종류를 판별한 후, FPGA 전용 ROM 전달 프로토콜(`CMD_ZMX_ROM_START / DATA / END`)을 통해 SDRAM 카트리지 영역(`0x500000` for Slot 1, `0x400000` for Slot 2)으로 전체 롬을 초고속 스트리밍 전송합니다.
3. **하드웨어 매퍼 실행 단계**:
   - 전송이 완료되면 `zmx_bridge`가 카트리지 영역에 대한 SPI 가로채기(`slot_mem`)를 비활성화하고 코어 리셋을 인가합니다.
   - 이후 MSX의 메인 CPU(Z80/R800)는 **0 WAIT 상태로 FPGA 하드웨어 매퍼(`megaram.vhd`)를 직접 구동**하여 네이티브 실기 100% 동일 속도로 게임을 실행합니다.

---

## 6. 지원 하드웨어 매퍼 (`megaram.vhd`)

FPGA 내부의 `megaram` 블록이 3비트 `mapsel` 제어를 통해 다음 5가지 표준 매퍼를 하드웨어적으로 완벽 지원합니다:

| 매퍼 ID | 매퍼 형식 (`mapsel`) | 뱅크 크기 | 뱅크 스위칭 주소 및 특징 |
| :---: | :--- | :---: | :--- |
| **`0`** | **Konami SCC / SCC+** (`000`) | 8KB | `5000h`, `7000h`, `9000h`, `B000h` / `9800h`, `B800h` SCC 사운드 웨이브 지원 |
| **`1`** | **ASCII-8K** (`001`) | 8KB | `6000h`, `6800h`, `7000h`, `7800h` 뱅크 선택 / 최대 2MB 롬 및 SRAM 지원 |
| **`2`** | **Konami 4 (without SCC)** (`010`) | 8KB | Bank 0(4000h-5FFFh) 고정(0), `6000h`(Bank 1), `8000h`(Bank 2), `A000h`(Bank 3) / SCC 사운드 차단 |
| **`3`** | **ASCII-16K** (`011`) | 16KB | `6000h`(Page 1), `7000h`(Page 2) 뱅크 선택 |
| **`4`** | **Plain ROM** (`100`) | 비뱅크 | 16KB / 32KB / 48KB / 64KB 선형 매핑, 뱅크 레지스터 쓰기 차단 |

---

## 7. SPI 프로토콜 사양 (`EXT_BUS`)

### 7.1 SPI 커맨드 세트
| 커맨드 | 값 | 페이로드 | 동작 설명 |
| :--- | :---: | :--- | :--- |
| `CMD_ZMX_POLL` | `0x68` | `[15:8]`: cmd, `[0]`: pending | 실시간 메모리/IO 요청 폴링 (런처 모드) |
| `CMD_ZMX_ADDR` | `0x69` | `addr` (16비트), `wdata` (8비트) | 실시간 주소 및 쓰기 데이터 수신 |
| `CMD_ZMX_RESP` | `0x6A` | `rdata` (8비트) | 실시간 읽기 응답 반환 및 CPU WAIT 해제 |
| **`CMD_ZMX_ROM_START`** | **`0x70`** | `[10:8]`: mapper_type, `[0]`: slot | ROM 스트리밍 개시, CPU 일시정지, SDRAM 쓰기 채널 획득 |
| **`CMD_ZMX_ROM_DATA`** | **`0x71`** | `[15:0]`: 16비트 워드 데이터 | SDRAM 2바이트 순차 고속 기록 (주소 자동 증가) |
| **`CMD_ZMX_ROM_END`** | **`0x72`** | 없음 | ROM 전송 완료, `rom_active` 래치, 하드웨어 구동을 위한 약 23ms 클린 코어 리셋 트리거 |

### 7.2 런처 실시간 메모리/IO 핸드셰이크 시퀀스
런처 모드(ROM 실행 전)에서 HPS와 FPGA 간의 16비트 SPI 통신은 다음 순서로 동기화됩니다:
```
[HPS: Main_MiSTer]                                    [FPGA: zmx_bridge]
       │                                                      │
       │── 1. spi_uio_cmd_cont(CMD_ZMX_POLL) ───────────────>│ (byte_cnt=0: 커맨드 수신)
       │                                                      │  ext_dout <= {cmd, pending}
       │── 2. spi_w(0) ──────────────────────────────────────>│ (byte_cnt=1: 상태 전송)
       │<─ status 반환 ([0]: pending) ────────────────────────│
       │   DisableIO()                                        │
       │                                                      │
(pending == 1 인 경우)                                         │
       │                                                      │
       │── 3. spi_uio_cmd_cont(CMD_ZMX_ADDR) ───────────────>│ (byte_cnt=0: 커맨드 수신)
       │                                                      │  ext_dout <= req_addr
       │── 4. addr = spi_w(0) ───────────────────────────────>│ (byte_cnt=1: 주소 전송)
       │                                                      │  ext_dout <= req_wdata
       │── 5. wdata = spi_w(0) ──────────────────────────────>│ (byte_cnt=2: 쓰기데이터 전송)
       │   DisableIO()                                        │
       │                                                      │
  [msxread / msxwrite 실행]                                    │
       │                                                      │
       │── 6. spi_uio_cmd_cont(CMD_ZMX_RESP) ───────────────>│ (byte_cnt=0: 커맨드 수신)
       │── 7. spi_w(rdata) ──────────────────────────────────>│ (byte_cnt=1: rdata 수신)
       │   DisableIO()                                        │  req_pending <= 0
       │                                                      │  cpu_wait_n <= 1 (WAIT 해제!)
```

### 7.3 고속 롬 스트리밍 시퀀스
사용자가 런처에서 게임 롬을 선택했을 때 고속으로 SDRAM에 전송하는 시퀀스입니다:
```
[HPS: zmxdrive]                                       [FPGA: zmx_bridge]
       │                                                      │
       │── 1. spi_uio_cmd_cont(CMD_ZMX_ROM_START) ───────────>│ rom_req <= 1 (CPU WAIT 강제 정지)
       │── 2. spi_w({mapper_type, slot}) ────────────────────>│ rom_slot, rom_map 설정, rom_addr <= 0
       │   DisableIO()                                        │
       │                                                      │
       │── 3. spi_uio_cmd_cont(CMD_ZMX_ROM_DATA) ────────────>│
       │── 4. spi_w(word_0) ─────────────────────────────────>│ SDRAM[rom_addr++] <= byte0, byte1
       │   ... (전체 롬 데이터 연속 16비트 워드 전송)          │
       │   DisableIO()                                        │
       │                                                      │
       │── 5. spi_uio_cmd_cont(CMD_ZMX_ROM_END) ─────────────>│ rom_req <= 0 (SDRAM 채널 해제)
       │── 6. spi_w(0) ──────────────────────────────────────>│ rom_active <= 1 (하드웨어 매퍼 온)
       │   DisableIO()                                        │ core_reset 트리거 (~23ms)
       │                                                      │ 
       │   [MSX 코어가 전송된 롬으로 리셋되어 즉시 게임 부팅!] │ (0 WAIT 네이티브 속도 실행)
```

### 7.4 초고속 세이프티 타임아웃 (~93µs)
- 런처 모드에서 Z80 CPU 클럭(21.48MHz) 기준 **2,000 클럭 (약 93µs)** 동안 HPS 응답이 없으면 타임아웃이 발동합니다.
- 타임아웃 발생 시 즉시 `cpu_wait_n <= 1`로 CPU를 릴리즈하고 오픈 버스 기본값(`0xFF`)을 반환하여, **부팅 시 슬롯 검색에서 지연이 누적되어 화면이 멈추는 문제를 완벽 차단**합니다.

### 7.5 리셋 시 카트리지 메모리 보존
`emsx_top.vhd`의 초기화 시퀀서(`RstSeq`)에서 `pRomActive1` 또는 `pRomActive2`가 활성화된 경우 슬롯 영역(`0x500000`, `0x400000`)의 SDRAM 초기화 클리어링을 건너뛰도록 처리되어, 게임 실행 시 코어가 리셋되어도 전송된 롬이 손상되지 않고 즉시 부팅됩니다.

---

## 8. 빌드 및 배포 가이드

### 8.1 ZMXDRIVE 엔진 빌드 (`RPMP2`)
```bash
cd /home/msx/RPMP2/zmx
make
# 결과물: zmxdrive.zxl
```

### 8.2 `Main_MiSTer` 크로스 컴파일
```bash
cd /home/msx/Main_MiSTer
export PATH=/home/msx/Main_MiSTer/gcc-arm-10.2-2020.11-x86_64-arm-none-linux-gnueabihf/bin:$PATH
make -j$(nproc)
# 결과물: bin/MiSTer
```

### 8.3 `MSX_MiSTer` FPGA 코어 컴파일 (Quartus Prime)
```bash
cd /home/msx/MSX_MiSTer
export PATH=/home/msx/intelFPGA_lite/23.1std/quartus/bin:$PATH
quartus_sh --flow compile MSX
# 결과물: output_files/MSX.rbf
```

### 8.4 SD 카드 / USB 원클릭 자동 배포 (`misterfpga_to_sd.sh`)
```bash
# 마운트된 드라이브 자동 감지 및 rsync 동기화
./misterfpga_to_sd.sh

# 또는 경로 직접 지정
./misterfpga_to_sd.sh /media/msx/MiSTer_Data
```
동기화 항목:
- `MiSTer` 실행 바이너리 → `/MiSTer`
- `MSX.rbf` FPGA 코어 → `/_Computer/MSX.rbf`
- `X68000.rbf` FPGA 코어 → `/_Computer/X68000.rbf`
- `boot.vhd` 256MB 부팅 디스크 → `/games/MSX/boot.vhd`
- `*.mgl` 런처 스크립트 → `/games/MSX/`
- ZMX 롬 데이터 파일들 → `/games/MSX/roms/`