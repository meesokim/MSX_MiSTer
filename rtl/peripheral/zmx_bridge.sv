//============================================================================
//  ZMX Bridge for MiSTer MSX Core
//  Connects MSX Slot 2 / IO Bus to HPS via MiSTer EXT_BUS (SPI)
//  Supports:
//   - Launcher I/O / Memory cycles via SPI
//   - Hardware ROM Delivery: Streams ROM data into cartridge SDRAM space
//   - Hardware Mapper Handoff: MSX_MiSTer runs the game ROM directly in hardware
//============================================================================

`timescale 1ns / 1ps

module zmx_bridge
(
	input             clk_sys,
	input             reset,
	input             init_reset,
	input             user_reset,

	// MiSTer EXT_BUS interface
	inout      [35:0] EXT_BUS,

	// Configuration / Control
	input             enable,          // 1 = ZMX Bridge enabled
	input             slot_sel,        // 0 = Slot 1, 1 = Slot 2

	// MSX Slot bus interface
	input             slt_cs,          // Slot selected (Active High)
	input             slt_merq_n,      // Memory Request (Active Low)
	input             slt_rfsh_n,      // Refresh (Active Low). High during a real memory cycle
	input             slt_iorq_n,      // IO Request (Active Low)
	input             slt_rd_n,        // Read (Active Low)
	input             slt_wr_n,        // Write (Active Low)
	input             slt_m1_n,        // M1 (Active Low). Low during interrupt acknowledge
	input             slt_busdir,      // 1 = internal MSX I/O device owns this port
	input      [15:0] slt_addr,        // 16-bit address
	input       [7:0] slt_wdata,       // 8-bit write data
	output      [7:0] slt_rdata,       // 8-bit read data
	output            slt_rdata_en,    // 1 = read data valid
	output reg        slt_rdata_io,    // 1 = read data is an I/O response (not slot memory)
	output            cpu_wait_n,      // CPU Wait signal (Active Low)

	// ROM Loader interface to emsx_top
	output reg        rom_req = 0,
	output reg        rom_wr = 0,
	input             rom_ack,
	output reg        rom_slot = 0,
	output reg [20:0] rom_addr = 0,
	output reg  [7:0] rom_data = 0,
	output reg  [2:0] rom_map1 = 0,
	output reg  [2:0] rom_map2 = 0,
	output reg        rom_active1 = 0,
	output reg        rom_active2 = 0,
	output reg        core_reset = 0,
	output reg        vram_dma = 0,
	output reg        mv2_buf_active = 0,
	output reg [15:0] audio_l = 0,
	output reg [15:0] audio_r = 0
);

// SPI commands (matching Main_MiSTer / zmxdrive)
localparam CMD_ZMX_POLL        = 8'h68;
localparam CMD_ZMX_ADDR        = 8'h69;
localparam CMD_ZMX_RESP        = 8'h6A;
localparam CMD_ZMX_MV2_STATUS  = 8'h6B;
localparam CMD_ZMX_ROM_START   = 8'h78;
localparam CMD_ZMX_ROM_DATA    = 8'h79;
localparam CMD_ZMX_ROM_END     = 8'h7A;
localparam CMD_ZMX_ROM_UNMOUNT = 8'h7B;
localparam CMD_ZMX_MV2_FRAME   = 8'h7C;
localparam CMD_ZMX_MV2_AUDIO   = 8'h7D;
localparam CMD_ZMX_MV2_STOP    = 8'h7E;
localparam CMD_ZMX_MV2_SWAP    = 8'h7F;

// Commands matching zmxbus.h
localparam RD_SLTSL1 = 8'h00;
localparam WR_SLTSL1 = 8'h01;
localparam RD_SLTSL2 = 8'h10;
localparam WR_SLTSL2 = 8'h11;
localparam RD_IO     = 8'h02;
localparam WR_IO     = 8'h03;

// EXT_BUS signal breakdown
wire        io_strobe = EXT_BUS[33];
wire        io_enable = EXT_BUS[34];
wire [15:0] io_din    = EXT_BUS[31:16];

reg         ext_active = 0;
reg  [15:0] ext_dout = 16'h0000;

assign EXT_BUS[32]   = ext_active;
assign EXT_BUS[15:0] = ext_active ? ext_dout : 16'hZZZZ;

// Transaction latches
reg        req_pending = 0;
reg  [7:0] req_cmd     = 8'h00;
reg [15:0] req_addr    = 16'h0000;
reg  [7:0] req_wdata   = 8'h00;

// State machine for MSX Slot detection
typedef enum logic [1:0] {
	S_IDLE,
	S_WAIT_HPS,
	S_DONE
} state_t;

state_t state = S_IDLE;

// SPI communication handler registers
reg [7:0]  spi_cmd     = 8'h00;
reg [15:0] byte_cnt    = 0;
reg [23:0] timeout_cnt = 0;
reg [2:0]  hold_cnt    = 0;

// Reset timer for launching the game cleanly
reg [19:0] reset_timer = 0;

// 8192-word circular FIFO for CMD_ZMX_ROM_DATA & CMD_ZMX_MV2_FRAME streaming
reg [15:0] rom_fifo[8192];
reg [12:0] fifo_wptr       = 0;
reg [12:0] fifo_rptr       = 0;
reg [13:0] fifo_cnt        = 0;
reg [15:0] cur_word        = 0;
reg  [1:0] data_seq        = 0;
reg        rom_end_pending = 0;
reg        rom_no_reset    = 0;
reg        mv2_page        = 0;
reg        vram_end_pending = 0;

// 32KB Dual-Port M10K BRAM double-buffer (2x 16KB banks) for zero-wait MV2 frames (0x8000..0xBFFF)
(* ramstyle = "M10K" *) reg [7:0] mv2_buf[32768];
reg        mv2_rbank      = 0;
reg        mv2_wbank      = 0;
reg [13:0] mv2_waddr      = 0;
reg        mv2_wr_hi      = 0;
reg  [7:0] mv2_hi_byte    = 0;
reg  [7:0] mv2_rdata      = 8'hFF;

// 16384-word (8192 stereo samples = ~185.7ms @ 44.1kHz) PCM FIFO for MV2 audio
(* ramstyle = "M10K" *) reg [15:0] pcm_fifo[16384];
reg [13:0] pcm_wptr        = 0;
reg [13:0] pcm_rptr        = 0;
reg [14:0] pcm_cnt         = 0;
reg  [8:0] pcm_div         = 0;
reg        pcm_pop_seq     = 0;

wire active_slot_rom = slot_sel ? rom_active2 : rom_active1;
wire new_rom_word    = io_enable && io_strobe && ((byte_cnt >= 1) && (spi_cmd == CMD_ZMX_ROM_DATA));
wire new_mv2_word    = io_enable && io_strobe && ((byte_cnt >= 2) && (spi_cmd == CMD_ZMX_MV2_FRAME));
wire new_pcm_word    = io_enable && io_strobe && (byte_cnt >= 1) && (spi_cmd == CMD_ZMX_MV2_AUDIO);
wire pcm_push        = new_pcm_word && (pcm_cnt < 15'd16382);
wire target_slot     = io_din[7] ? slot_sel : io_din[0];
wire usr_reset_flag  = reset && !core_reset && !active_slot_rom;

reg  [7:0] slt_rdata_reg    = 8'hFF;
reg        slt_rdata_en_reg = 1'b0;

// Zero-wait read hit on 16KB MV2 BRAM (0x8000..0xBFFF)
wire mv2_hit = enable && !active_slot_rom && !reset && mv2_buf_active && slt_cs && !slt_merq_n && !slt_rd_n && (slt_addr[15:14] == 2'b10);

assign slt_rdata    = mv2_hit ? mv2_rdata : slt_rdata_reg;
assign slt_rdata_en = mv2_hit | slt_rdata_en_reg;

// When a game ROM is active, do NOT intercept memory cycles -- MSX hardware runs it directly!
// Only intercept I/O port 0x77 (Zemina90 mapper) if needed; never stall BIOS on unmapped I/O (e.g. 0xBA).
wire slot_mem = enable && !active_slot_rom && !reset && !mv2_hit && slt_cs && !slt_merq_n && (!slt_rd_n || !slt_wr_n);
wire slot_io  = enable && !active_slot_rom && !reset && slt_m1_n && !slt_iorq_n && slt_merq_n && !slt_busdir && !slt_wr_n && (slt_addr[7:0] == 8'h77);
wire is_read  = (req_cmd == RD_SLTSL1) || (req_cmd == RD_SLTSL2) || (req_cmd == RD_IO);

assign cpu_wait_n = ~(
	(state == S_WAIT_HPS) ||
	(state == S_IDLE && (slot_mem || slot_io))
);

always @(posedge clk_sys) begin
	if (init_reset || !enable) begin
		state           <= S_IDLE;
		req_pending     <= 0;
		req_cmd         <= 8'h00;
		req_addr        <= 16'h0000;
		req_wdata       <= 8'h00;
		slt_rdata_reg    <= 8'hFF;
		slt_rdata_en_reg <= 0;
		slt_rdata_io    <= 0;
		mv2_buf_active  <= 0;
		mv2_rbank       <= 0;
		mv2_wbank       <= 0;
		mv2_waddr       <= 0;
		mv2_wr_hi       <= 0;
		timeout_cnt     <= 0;
		hold_cnt        <= 0;

		ext_active      <= 0;
		ext_dout        <= 16'h0000;
		spi_cmd         <= 8'h00;
		byte_cnt        <= 0;

		rom_req         <= 0;
		rom_wr          <= 0;
		rom_slot        <= 0;
		rom_addr        <= 0;
		rom_data        <= 0;
		cur_word        <= 0;
		fifo_wptr       <= 0;
		fifo_rptr       <= 0;
		fifo_cnt        <= 0;
		rom_end_pending <= 0;
		rom_no_reset    <= 0;
		vram_dma        <= 0;
		mv2_page        <= 0;
		vram_end_pending <= 0;
		data_seq        <= 0;
		pcm_wptr        <= 0;
		pcm_rptr        <= 0;
		pcm_cnt         <= 0;
		pcm_div         <= 0;
		pcm_pop_seq     <= 0;
		audio_l         <= 0;
		audio_r         <= 0;
		rom_active1     <= 0;
		rom_active2     <= 0;
		rom_map1        <= 0;
		rom_map2        <= 0;
		core_reset      <= 0;
		reset_timer     <= 0;
	end else begin
		// Return to ZMXDrive launcher on explicit user/OSD reset
		if (user_reset && !core_reset) begin
			rom_active1    <= 0;
			rom_active2    <= 0;
			mv2_buf_active <= 0;
			mv2_rbank      <= 0;
			mv2_wbank      <= 0;
		end
		if (reset) begin
			mv2_buf_active <= 0;
			mv2_rbank      <= 0;
			mv2_wbank      <= 0;
		end

		// Synchronous 32KB (2x 16KB) MV2 BRAM read/write (1-clock M10K latency, zero Z80 wait)
		mv2_rdata <= mv2_buf[{mv2_rbank, slt_addr[13:0]}];
		if (new_mv2_word) begin
			mv2_buf[{mv2_wbank, mv2_waddr}] <= io_din[7:0];
			mv2_hi_byte                     <= io_din[15:8];
			mv2_waddr                       <= mv2_waddr + 1'd1;
			mv2_wr_hi                       <= 1'b1;
		end else if (mv2_wr_hi) begin
			mv2_buf[{mv2_wbank, mv2_waddr}] <= mv2_hi_byte;
			mv2_waddr                       <= mv2_waddr + 1'd1;
			mv2_wr_hi                       <= 1'b0;
		end

		// Core reset timer (persists across reset so full ~23ms cold reset pulse completes)
		if (reset_timer != 0) begin
			reset_timer <= reset_timer - 1'd1;
			core_reset  <= 1'b1;
		end else begin
			core_reset  <= 1'b0;
		end

		// PCM FIFO push & exact 44.1kHz stereo playback (21.47727MHz / 487 = 44,101.17Hz: 486 div + 1 pop_seq)
		if (pcm_push) begin
			pcm_fifo[pcm_wptr] <= io_din;
			pcm_wptr           <= pcm_wptr + 1'd1;
		end

		if (io_enable && io_strobe && (byte_cnt == 0) && (io_din[7:0] == CMD_ZMX_MV2_STOP)) begin
			pcm_wptr    <= 0;
			pcm_rptr    <= 0;
			pcm_cnt     <= 0;
			pcm_div     <= 0;
			pcm_pop_seq <= 0;
			audio_l     <= 0;
			audio_r     <= 0;
		end else if (pcm_pop_seq) begin
			pcm_pop_seq <= 1'b0;
			audio_r     <= pcm_fifo[pcm_rptr];
			pcm_rptr    <= pcm_rptr + 1'd1;
			if (pcm_push) pcm_cnt <= pcm_cnt; // push 1 + pop 1
			else          pcm_cnt <= pcm_cnt - 1'd1;
		end else if (pcm_div >= 9'd485) begin
			pcm_div <= 9'd0;
			if (pcm_cnt >= 15'd2) begin
				audio_l     <= pcm_fifo[pcm_rptr];
				pcm_rptr    <= pcm_rptr + 1'd1;
				pcm_pop_seq <= 1'b1;
				if (pcm_push) pcm_cnt <= pcm_cnt; // push 1 + pop 1
				else          pcm_cnt <= pcm_cnt - 1'd1;
			end else begin
				if (pcm_push) pcm_cnt <= pcm_cnt + 1'd1;
			end
		end else begin
			pcm_div <= pcm_div + 1'd1;
			if (pcm_push) pcm_cnt <= pcm_cnt + 1'd1;
		end

		// FIFO push on SPI word strobe
		if (new_rom_word) begin
			rom_fifo[fifo_wptr] <= io_din;
			fifo_wptr           <= fifo_wptr + 1'd1;
		end

		// Sequencer draining FIFO into SDRAM (writes 2 bytes per 16-bit word)
		case (data_seq)
			2'd0: begin
				if (fifo_cnt != 0) begin
					cur_word  <= rom_fifo[fifo_rptr];
					fifo_rptr <= fifo_rptr + 1'd1;
					rom_data  <= rom_fifo[fifo_rptr][7:0];
					rom_wr    <= 1'b1;
					data_seq  <= 2'd1;
					if (new_rom_word) fifo_cnt <= fifo_cnt; // simultaneous push + pop
					else              fifo_cnt <= fifo_cnt - 1'd1; // pop
				end else begin
					rom_wr   <= 1'b0;
					data_seq <= 2'd0;
					if (new_rom_word) fifo_cnt <= fifo_cnt + 1'd1; // push
					if (rom_end_pending) begin
						rom_end_pending <= 1'b0;
						rom_req         <= 1'b0;
						if (!rom_slot) rom_active1 <= 1'b1;
						else           rom_active2 <= 1'b1;
						if (!rom_no_reset) reset_timer <= 20'd500000; // ~23ms cold reset when requested
					end else if (vram_end_pending) begin
						vram_end_pending <= 1'b0;
						vram_dma         <= 1'b0;
						rom_req          <= 1'b0;
					end
				end
			end
			2'd1: begin
				if (new_rom_word) fifo_cnt <= fifo_cnt + 1'd1; // push while writing
				rom_data <= cur_word[7:0];
				rom_wr   <= 1'b1;
				if (rom_ack) begin
					if (vram_dma && rom_addr[12:0] == 13'h17FF)
						rom_addr <= {6'd0, mv2_page, 14'h2000};
					else
						rom_addr <= rom_addr + 1'd1;
					rom_data <= cur_word[15:8];
					rom_wr   <= 1'b1;
					data_seq <= 2'd2;
				end
			end
			2'd2: begin
				if (new_rom_word) fifo_cnt <= fifo_cnt + 1'd1; // push while writing
				rom_data <= cur_word[15:8];
				rom_wr   <= 1'b1;
				if (rom_ack) begin
					if (vram_dma && rom_addr[12:0] == 13'h17FF)
						rom_addr <= {6'd0, mv2_page, 14'h2000};
					else
						rom_addr <= rom_addr + 1'd1;
					rom_wr   <= 1'b0;
					data_seq <= 2'd0;
				end
			end
			default: begin
				if (new_rom_word) fifo_cnt <= fifo_cnt + 1'd1;
				rom_wr   <= 1'b0;
				data_seq <= 2'd0;
			end
		endcase

		// --- SPI EXT_BUS handling ---
		if (!io_enable) begin
			ext_active <= 0;
			byte_cnt   <= 0;
			if (vram_dma) vram_end_pending <= 1'b1;
		end else if (io_strobe) begin
			byte_cnt <= byte_cnt + 1'd1;
			if (byte_cnt == 0) begin
				spi_cmd <= io_din[7:0];
				case (io_din[7:0])
					CMD_ZMX_POLL: begin
						ext_active <= 1;
						// First read word returns [15:8] = 0xA5 (magic signature), [7:0] = {usr_reset_flag, req_cmd[5:0], req_pending}
						ext_dout   <= {8'hA5, usr_reset_flag, req_cmd[5:0], req_pending};
					end
					CMD_ZMX_ADDR: begin
						ext_active <= 1;
						// First read word returns 16-bit address
						ext_dout   <= req_addr;
					end
					CMD_ZMX_RESP: begin
						ext_active <= 0;
					end
					CMD_ZMX_ROM_START: begin
						ext_active      <= 0;
						vram_dma        <= 1'b0;
						vram_end_pending <= 1'b0;
						rom_req         <= 1'b1; // Halt CPU, engage SDRAM loader
						rom_addr        <= 21'd0;
						rom_wr          <= 1'b0;
						data_seq        <= 2'd0;
						fifo_wptr       <= 13'd0;
						fifo_rptr       <= 13'd0;
						fifo_cnt        <= 14'd0;
						rom_end_pending <= 1'b0;
						req_pending     <= 1'b0;
					end
					CMD_ZMX_ROM_DATA: begin
						ext_active <= 1;
						ext_dout   <= {2'b10, fifo_cnt};
					end
					CMD_ZMX_ROM_END: begin
						ext_active <= 0;
						if (fifo_cnt == 0 && data_seq == 2'd0) begin
							rom_req <= 1'b0; // Release loader
							if (!rom_slot) rom_active1 <= 1'b1;
							else           rom_active2 <= 1'b1;
							if (!rom_no_reset) reset_timer <= 20'd500000; // ~23ms cold reset when requested
						end else begin
							rom_end_pending <= 1'b1;
						end
					end
					CMD_ZMX_ROM_UNMOUNT: begin
						ext_active      <= 0;
						vram_dma        <= 1'b0;
						vram_end_pending <= 1'b0;
						rom_req         <= 1'b0;
						rom_wr          <= 1'b0;
						data_seq        <= 2'd0;
						fifo_wptr       <= 13'd0;
						fifo_rptr       <= 13'd0;
						fifo_cnt        <= 14'd0;
						rom_end_pending <= 1'b0;
						rom_active1     <= 1'b0;
						rom_active2     <= 1'b0;
						rom_map1        <= 3'd0;
						rom_map2        <= 3'd0;
						reset_timer     <= 20'd500000;
					end
					CMD_ZMX_MV2_FRAME: begin
						ext_active     <= 0;
						mv2_buf_active <= 1'b1;
						mv2_waddr      <= 14'd0;
						mv2_wr_hi      <= 1'b0;
					end
					CMD_ZMX_MV2_AUDIO: begin
						ext_active <= 0;
					end
					CMD_ZMX_MV2_STOP: begin
						ext_active       <= 0;
						vram_dma         <= 1'b0;
						vram_end_pending <= 1'b0;
						mv2_buf_active   <= 1'b0;
						mv2_rbank        <= 1'b0;
						mv2_wbank        <= 1'b0;
					end
					CMD_ZMX_MV2_SWAP: begin
						ext_active     <= 0;
						mv2_buf_active <= 1'b1;
					end
					CMD_ZMX_MV2_STATUS: begin
						ext_active <= 1;
						ext_dout   <= {1'b0, pcm_cnt};
					end
					default: begin
						ext_active <= 0;
					end
				endcase
			end else if (byte_cnt == 1) begin
				if (spi_cmd == CMD_ZMX_POLL) begin
					// Word 1: HPS is reading status word. Keep status data valid on bus!
					ext_active <= 1;
					ext_dout   <= {8'hA5, usr_reset_flag, req_cmd[5:0], req_pending};
				end else if (spi_cmd == CMD_ZMX_ADDR) begin
					// Legacy mode - Word 1: HPS reads req_addr
					ext_active <= 1;
					ext_dout   <= req_addr;
				end else if (spi_cmd == CMD_ZMX_RESP) begin
					// Legacy mode: HPS sends back read data: io_din[7:0]
					slt_rdata_reg <= io_din[7:0];
					req_pending <= 0; // Handshake: clear pending -> releases CPU WAIT
				end else if (spi_cmd == CMD_ZMX_ROM_START) begin
					// Word 1: [7:0] = slot (0=Slot 1, 1=Slot 2, bit6=no_reset direct jump, bit7=auto slot_sel), [10:8] = mapper_type
					rom_slot     <= target_slot;
					rom_no_reset <= io_din[6];
					if (!target_slot) begin
						rom_map1    <= io_din[10:8];
						rom_active1 <= 0;
					end else begin
						rom_map2    <= io_din[10:8];
						rom_active2 <= 0;
					end
				end else if (spi_cmd == CMD_ZMX_ROM_DATA) begin
					// Word 1+: 16-bit ROM data word
					ext_active <= 1;
					ext_dout   <= {2'b10, fifo_cnt};
				end else if (spi_cmd == CMD_ZMX_MV2_FRAME) begin
					// Word 1: select write bank (io_din[0]) & reset BRAM write pointer to 0x0000
					mv2_wbank <= io_din[0];
					mv2_waddr <= 14'd0;
					mv2_wr_hi <= 1'b0;
				end else if (spi_cmd == CMD_ZMX_MV2_SWAP) begin
					// Word 1: switch Z80 read bank (io_din[0]) to the preloaded buffer
					mv2_rbank <= io_din[0];
				end else if (spi_cmd == CMD_ZMX_MV2_STATUS) begin
					// Word 1: return exact hardware PCM FIFO word count
					ext_active <= 1;
					ext_dout   <= {1'b0, pcm_cnt};
				end
			end else begin
				// Subsequent words (byte_cnt >= 2)
				if (spi_cmd == CMD_ZMX_ROM_DATA) begin
					ext_active <= 1;
					ext_dout   <= {2'b10, fifo_cnt};
				end else if (spi_cmd == CMD_ZMX_POLL) begin
					if (byte_cnt == 2) begin
						// Word 2: HPS is reading req_addr! Keep req_addr valid on bus!
						ext_active <= 1;
						ext_dout   <= req_addr;
					end else if (byte_cnt == 3) begin
						if (is_read) begin
							// Word 3: Single-session read complete! HPS sent rdata in io_din[7:0]
							slt_rdata_reg <= io_din[7:0];
							req_pending   <= 0; // Releases CPU WAIT immediately!
							ext_active    <= 0;
						end else begin
							// Word 3: HPS is reading req_wdata! Keep wdata valid on bus!
							ext_active <= 1;
							ext_dout   <= {8'h00, req_wdata};
						end
					end else if (byte_cnt == 4 && !is_read) begin
						// Word 4: Single-session write complete! HPS ack received
						req_pending <= 0; // Releases CPU WAIT!
						ext_active  <= 0;
					end
				end
			end
		end

		// --- MSX Slot Bus Cycle State Machine ---
		if (reset) begin
			state            <= S_IDLE;
			req_pending      <= 0;
			slt_rdata_en_reg <= 0;
			slt_rdata_io     <= 0;
			timeout_cnt      <= 0;
			hold_cnt         <= 0;
		end else case (state)
			S_IDLE: begin
				slt_rdata_en_reg <= 0;
				slt_rdata_io     <= 0;
				hold_cnt         <= 0;
				if (slot_mem && !slt_rd_n) begin
					timeout_cnt <= 0;
					req_pending <= 1;
					req_cmd     <= slot_sel ? RD_SLTSL2 : RD_SLTSL1;
					req_addr    <= slt_addr;
					state       <= S_WAIT_HPS;
				end else if (slot_mem && !slt_wr_n) begin
					timeout_cnt <= 0;
					req_pending <= 1;
					req_cmd     <= slot_sel ? WR_SLTSL2 : WR_SLTSL1;
					req_addr    <= slt_addr;
					req_wdata   <= slt_wdata;
					state       <= S_WAIT_HPS;
				end else if (slot_io && !slt_rd_n) begin
					timeout_cnt <= 0;
					req_pending <= 1;
					req_cmd     <= RD_IO;
					req_addr    <= slt_addr;
					state       <= S_WAIT_HPS;
				end else if (slot_io && !slt_wr_n) begin
					timeout_cnt <= 0;
					req_pending <= 1;
					req_cmd     <= WR_IO;
					req_addr    <= slt_addr;
					req_wdata   <= slt_wdata;
					state       <= S_WAIT_HPS;
				end
			end

			S_WAIT_HPS: begin
				// Handshake complete when HPS responds with CMD_ZMX_RESP (which clears req_pending)
				if (!req_pending) begin
					slt_rdata_en_reg <= is_read;
					slt_rdata_io     <= (req_cmd == RD_IO);
					hold_cnt         <= 3'd3;
					state            <= S_DONE;
				end else begin
					timeout_cnt <= timeout_cnt + 1'd1;
					// 21.48MHz clock: 2150000 cycles = ~100ms timeout (survives HPS UI/OS scheduling jitter)
					if (timeout_cnt >= 24'd2150000) begin
						// Safety Timeout: Release CPU and return 0xFF to prevent hang/black screen
						slt_rdata_reg    <= 8'hFF;
						slt_rdata_en_reg <= is_read;
						slt_rdata_io     <= (req_cmd == RD_IO);
						hold_cnt         <= 3'd3;
						req_pending      <= 0;
						state            <= S_DONE;
					end
				end
			end

			S_DONE: begin
				if (slt_rd_n && slt_wr_n) begin
					slt_rdata_en_reg <= 0;
					slt_rdata_io     <= 0;
					state            <= S_IDLE;
				end
			end
		endcase
	end
end

endmodule
