// ============================================================================
// tb_blockdev.sv — gb_host + gb_blockdev against the MCU's on-demand file
// commands (sim/mcu_ondemand.svh), with the Mac side played by this bench:
// it raises sd_rd/sd_wr like scsi.v and floppy_sd.v and checks every byte.
// Fast (seconds); the whole-core boot is sim/tb_gamebub.sv.
//
//   sim/run_blockdev_tb.sh             # little-endian host packing
//   sim/run_blockdev_tb.sh +host_be    # big-endian host packing
//   sim/run_blockdev_tb.sh +no_floppy  # floppy not selected
//   sim/run_blockdev_tb.sh +hd=<image> # print the first sectors of a real
//                                      # image as the Mac receives them
//
// Checks: sizes and mounts (a 40 MiB hard disk, past the old 18.5 MiB cap,
// and a DiskCopy-sized floppy that ends mid-sector), sequential and random
// reads through the read cache, the zero padding past the end of an image,
// out-of-range sectors, writes (data, cache coherency, the partial last
// sector, which must not grow the file), the delayed FileFlush, and a
// re-mount after CoreHalt/CoreRun.
// ============================================================================
`timescale 1ps/1ps
`default_nettype none

module tb_blockdev;

	localparam integer VDNUM = 7;
	localparam longint HD_SIZE = 64'd41943040 + 64'd700;   // 40 MiB + a partial sector
	localparam longint FD_SIZE = 64'd1474644;              // 1.44 MB + DiskCopy header

	reg clk_sys = 1'b0;
	always #15385 clk_sys = ~clk_sys;                       // 32.5 MHz
	reg reset = 1'b1;

	// ---- host bus ----
	reg         h_en = 1'b0, h_wr = 1'b0;
	reg  [31:0] h_addr = 32'd0, h_wdata = 32'd0;
	wire [31:0] h_rdata;
	wire        h_done;
	reg         c_req = 1'b0;
	wire        c_busy, c_done, c_error;
	bit         host_be = 1'b0;
	bit         bus_lock = 1'b0;

	task automatic mem_xfer(input bit wr, input [31:0] a, input [31:0] d, output [31:0] q);
		while (bus_lock) @(posedge clk_sys);
		bus_lock = 1'b1;
		h_en = 1'b1; h_wr = wr; h_addr = a; h_wdata = d;
		@(posedge clk_sys);
		forever begin
			@(posedge clk_sys);
			if (h_done) break;
		end
		q    = h_rdata;
		h_en = 1'b0;
		bus_lock = 1'b0;
	endtask
	task automatic mem_write(input [31:0] a, input [31:0] d);
		reg [31:0] dummy;
		mem_xfer(1'b1, a, d, dummy);
	endtask
	task automatic mem_read(input [31:0] a, output [31:0] q);
		mem_xfer(1'b0, a, 32'd0, q);
	endtask
	task automatic host_cmd(input [15:0] op, input [31:0] p1, output [31:0] r0);
		mem_write(32'hF000_0000, {16'd0, op});
		mem_write(32'hF000_0004, p1);
		c_req = 1'b1;
		forever begin
			@(posedge clk_sys);
			if (c_done || c_error) break;
		end
		mem_read(32'hF000_0000, r0);
		c_req = 1'b0;
		forever begin
			@(posedge clk_sys);
			if (!c_done && !c_error) break;
		end
	endtask

	`include "mcu_ondemand.svh"

	// ---- DUT: gb_host + gb_blockdev, a trivial SDRAM behind both ----
	wire        core_reset, rom_loading, rom_loaded, mount_req, host_le, focus;
	wire [31:0] status;
	wire  [3:0] file_present;
	wire [127:0] file_size_flat;
	wire        hs_req, hs_we, bs_req, bs_we;
	wire [23:0] hs_addr, bs_addr;
	wire [15:0] hs_din, bs_din;
	reg         hs_ack = 1'b0, bs_ack = 1'b0;
	reg  [15:0] hs_dout = 16'd0, bs_dout = 16'd0;
	wire         cc_load;
	wire [191:0] cc_params;
	wire  [95:0] cc_results;
	wire         buf_en, buf_we;
	wire  [10:0] buf_addr;
	wire  [31:0] buf_wdata, buf_rdata;
	wire  [31:0] dbg_bd, dbg_cc, dbg_hd, dbg_fd;

	reg  [15:0] sdram [0:(1<<24)-1];
	always @(posedge clk_sys) begin
		hs_ack <= hs_req && !hs_ack;
		if (hs_req && !hs_ack) begin
			if (hs_we) sdram[hs_addr] <= hs_din;
			hs_dout <= sdram[hs_addr];
		end
		bs_ack <= bs_req && !bs_ack;
		if (bs_req && !bs_ack) begin
			if (bs_we) sdram[bs_addr] <= bs_din;
			bs_dout <= sdram[bs_addr];
		end
	end

	gb_host host (
		.clk (clk_sys), .reset (reset),
		.mem_enable (h_en), .mem_write (h_wr), .mem_address (h_addr),
		.mem_dataWrite (h_wdata), .mem_dataRead (h_rdata), .mem_done (h_done),
		.cmd_request (c_req), .cmd_busy (c_busy), .cmd_done (c_done), .cmd_error (c_error),
		.sd_req (hs_req), .sd_we (hs_we), .sd_addr (hs_addr), .sd_din (hs_din),
		.sd_ack (hs_ack), .sd_dout (hs_dout),
		.core_reset (core_reset), .rom_loading (rom_loading), .rom_loaded (rom_loaded),
		.status (status), .mount_req (mount_req), .host_le (host_le), .focus (focus),
		.ptr_default (), .ptr_speed (),
		.file_present (file_present), .file_size_flat (file_size_flat),
		.cc_load (cc_load), .cc_params (cc_params), .cc_results (cc_results),
		.buf_en (buf_en), .buf_we (buf_we), .buf_addr (buf_addr),
		.buf_wdata (buf_wdata), .buf_rdata (buf_rdata),
		.dbg_blockdev (dbg_bd), .dbg_blockdev_cc (dbg_cc),
		.dbg_state (), .dbg_rom_word ()
	);

	reg  [VDNUM*32-1:0] sd_lba_flat = '0;
	reg  [VDNUM-1:0]    sd_rd = '0, sd_wr = '0;
	wire [VDNUM-1:0]    sd_ack, img_mounted;
	wire [12:0]         sd_buff_addr;
	wire [15:0]         sd_buff_dout;
	reg  [15:0]         wr_data [0:255];
	wire [15:0]         wr_word = wr_data[sd_buff_addr[7:0]];
	wire                sd_buff_wr, img_readonly;
	wire [63:0]         img_size;

	gb_blockdev #(.VDNUM(VDNUM), .FLUSH_IDLE(20000)) bd (
		.clk (clk_sys), .reset (reset),
		.file_present (file_present), .host_le (host_le), .mount_req (mount_req),
		.sd_lba_flat (sd_lba_flat), .sd_rd (sd_rd), .sd_wr (sd_wr), .sd_ack (sd_ack),
		.sd_buff_addr (sd_buff_addr), .sd_buff_dout (sd_buff_dout),
		.sd_buff_din_flat ({VDNUM{wr_word}}), .sd_buff_wr (sd_buff_wr),
		.img_mounted (img_mounted), .img_size (img_size), .img_readonly (img_readonly),
		.mem_req (bs_req), .mem_we (bs_we), .mem_addr (bs_addr), .mem_din (bs_din),
		.mem_ack (bs_ack), .mem_dout (bs_dout),
		.cc_request (c2_req), .cc_done (c2_done), .cc_error (c2_error),
		.cc_load (cc_load), .cc_params (cc_params), .cc_results (cc_results),
		.buf_en (buf_en), .buf_we (buf_we), .buf_addr (buf_addr),
		.buf_wdata (buf_wdata), .buf_rdata (buf_rdata),
		.dbg (dbg_bd), .dbg_cc (dbg_cc), .dbg_hd_size (dbg_hd), .dbg_fd_size (dbg_fd)
	);

	// ---- mounts ----
	longint mounted_size [0:VDNUM-1];
	integer mount_count  [0:VDNUM-1];
	initial for (int i = 0; i < VDNUM; i++) begin mounted_size[i] = -1; mount_count[i] = 0; end
	always @(posedge clk_sys) for (int i = 0; i < VDNUM; i++) if (img_mounted[i]) begin
		mounted_size[i] = img_size;
		mount_count[i]  = mount_count[i] + 1;
	end

	// ---- the Mac side ----
	integer errors = 0;
	task automatic check(input bit ok, input string what);
		if (!ok) begin
			errors = errors + 1;
			if (errors <= 20) $display("TB FAIL: %s", what);
		end
	endtask

	// Expected byte of a disk: what the card holds, 0 past the end.
	function automatic [7:0] disk_byte(input integer id, input longint off);
		disk_byte = (off < od_size[id]) ? od_byte(id, off) : 8'h00;
	endfunction

	reg [15:0] rd_data [0:255];
	always @(posedge clk_sys) if (sd_buff_wr) rd_data[sd_buff_addr[7:0]] <= sd_buff_dout;

	task automatic sector_io(input integer slot, input bit wr, input [31:0] lba);
		sd_lba_flat[slot*32 +: 32] = lba;
		if (wr) sd_wr[slot] = 1'b1; else sd_rd[slot] = 1'b1;
		forever begin @(posedge clk_sys); if (sd_ack[slot]) break; end
		sd_wr[slot] = 1'b0; sd_rd[slot] = 1'b0;
		forever begin @(posedge clk_sys); if (!sd_ack[slot]) break; end
		repeat (2) @(posedge clk_sys);
	endtask

	task automatic read_check(input integer slot, input integer id, input [31:0] lba, input string what);
		integer j, bad;
		longint off;
		reg [15:0] exp;
		sector_io(slot, 1'b0, lba);
		bad = 0;
		off = longint'(lba) * 512;
		for (j = 0; j < 256; j = j + 1) begin
			exp = {disk_byte(id, off + 2*j + 1), disk_byte(id, off + 2*j)};
			if (rd_data[j] !== exp) begin
				if (bad < 3) $display("TB:   %s lba %0d word %0d: got %04h want %04h", what, lba, j, rd_data[j], exp);
				bad = bad + 1;
			end
		end
		check(bad == 0, $sformatf("%s: lba %0d, %0d of 256 words wrong", what, lba, bad));
	endtask

	task automatic wait_idle();
		do @(posedge clk_sys); while (bd.st != 5'd0 || c2_req);
	endtask

	task automatic write_sector(input integer slot, input [31:0] lba, input [7:0] seed);
		integer j;
		for (j = 0; j < 256; j = j + 1) wr_data[j] = {seed ^ 8'(2*j + 1), seed + 8'(2*j)};
		sector_io(slot, 1'b1, lba);
		// gb_blockdev drops sd_ack first, then sends the FileWrite.
		wait_idle();
	endtask

	// ---- the run ----
	reg [31:0] r;
	integer    i, n0, f0;
	longint    sz0;
	initial begin
		host_be = $test$plusargs("host_be");
		od_latency_ps = 2_000_000;                        // 2 us: keep the bench fast
		begin : real_image
			string path;
			if ($value$plusargs("hd=%s", path)) begin
				// Show what the Mac receives from a real image's first sectors.
				od_open(0, path);
				repeat (5) @(posedge clk_sys);
				reset = 1'b0;
				repeat (5) @(posedge clk_sys);
				mem_write(32'h10A0_0000, host_be ? 32'h350E_ACF0 : 32'hF0AC_0E35);
				host_cmd(16'h0102, 0, r);
				host_cmd(16'h0100, 0, r);
				do @(posedge clk_sys); while (mount_count[2] == 0 || bd.st != 5'd0);
				for (i = 0; i < 3; i = i + 1) begin
					sector_io(0, 1'b0, i);
					$display("TB: %s lba %0d: %04h %04h %04h %04h %04h %04h %04h %04h", path, i,
					         rd_data[0], rd_data[1], rd_data[2], rd_data[3], rd_data[4], rd_data[5], rd_data[6], rd_data[7]);
				end
				$finish;
			end
		end
		od_synth(0, HD_SIZE);
		if (!$test$plusargs("no_floppy")) od_synth(2, FD_SIZE);

		repeat (5) @(posedge clk_sys);
		reset = 1'b0;
		repeat (5) @(posedge clk_sys);

		// The first ROM word decides the host's byte order (gb_host).
		mem_write(32'h10A0_0000, host_be ? 32'h350E_ACF0 : 32'hF0AC_0E35);
		host_cmd(16'h0102, 0, r);                         // SetupComplete
		host_cmd(16'h0100, 0, r);                         // CoreRun -> mount
		do @(posedge clk_sys); while (mount_count[2] == 0 || bd.st != 5'd0);
		repeat (10) @(posedge clk_sys);
		$display("TB: host_le=%0d mounts: hd=%0d (%0d B) pram=%0d (%0d B) floppy=%0d (%0d B)",
		         host_le, mount_count[0], mounted_size[0], mount_count[2], mounted_size[2],
		         mount_count[6], mounted_size[6]);
		check(host_le == !host_be, "byte order detection");
		check(mount_count[0] == 1 && mounted_size[0] == HD_SIZE, "hard disk mounted with its size");
		check(mount_count[2] == 1 && mounted_size[2] == 0, "PRAM presented empty");
		if ($test$plusargs("no_floppy"))
			check(mount_count[6] == 0, "unselected floppy not mounted");
		else
			check(mount_count[6] == 1 && mounted_size[6] == FD_SIZE, "floppy mounted with its size");

		// Sequential reads: one FileRead per 8 sectors.
		n0 = od_n_read;
		for (i = 0; i < 24; i = i + 1) read_check(0, 0, i, "hd sequential");
		$display("TB: 24 sequential sectors took %0d FileReads", od_n_read - n0);
		check(od_n_read - n0 == 3, "read cache: 3 FileReads for 24 sectors");

		// Random, far past the old 18.5 MiB limit, and back into the cache.
		read_check(0, 0, 32'd70000, "hd far");
		read_check(0, 0, 32'd70003, "hd far, cached");
		read_check(0, 0, 32'd12345, "hd random");
		read_check(0, 0, 32'd3, "hd early");

		// The last sector is partial (700 bytes into it); the one after is out of range.
		read_check(0, 0, 32'(HD_SIZE / 512), "hd partial last sector");
		read_check(0, 0, 32'(HD_SIZE / 512) + 1, "hd past the end");
		read_check(0, 0, 32'hFFFF_FFF0, "hd far past the end");

		// Writes: data reaches the card, and a cached copy is not served stale.
		read_check(0, 0, 32'd100, "hd before write");
		n0 = od_n_write;
		write_sector(0, 32'd101, 8'h5A);
		check(od_n_write - n0 == 1, "one FileWrite per written sector");
		read_check(0, 0, 32'd101, "hd read back written sector");
		begin : verify_write
			integer j, bad;
			bad = 0;
			for (j = 0; j < 256; j = j + 1)
				if ({od_byte(0, 101*512 + 2*j + 1), od_byte(0, 101*512 + 2*j)} !== {8'h5A ^ 8'(2*j + 1), 8'h5A + 8'(2*j)})
					bad = bad + 1;
			check(bad == 0, $sformatf("written sector on the card: %0d words wrong", bad));
		end
		read_check(0, 0, 32'd102, "hd neighbour of written sector");

		// Writing the partial last sector must not grow the file.
		sz0 = od_size[0];
		write_sector(0, 32'(HD_SIZE / 512), 8'hC3);
		check(od_size[0] == sz0, $sformatf("partial-sector write kept the size (%0d -> %0d)", sz0, od_size[0]));
		read_check(0, 0, 32'(HD_SIZE / 512), "hd partial last sector after write");
		// Out-of-range writes do nothing.
		n0 = od_n_write;
		write_sector(0, 32'(HD_SIZE / 512) + 5, 8'h11);
		check(od_n_write == n0, "out-of-range write ignored");

		// Floppy: reads (incl. its partial last sector) and a write.
		if (!$test$plusargs("no_floppy")) begin
			for (i = 0; i < 10; i = i + 1) read_check(6, 2, i, "floppy");
			read_check(6, 2, 32'(FD_SIZE / 512), "floppy partial last sector");
			write_sector(6, 32'd7, 8'h77);
			read_check(6, 2, 32'd7, "floppy read back written sector");
			read_check(0, 0, 32'd101, "hd still right after floppy traffic");
		end else begin
			read_check(6, 2, 32'd0, "unselected floppy reads zeros");
		end

		// Delayed flush of both disks.
		f0 = od_n_flush;
		repeat (60000) @(posedge clk_sys);
		wait_idle();
		$display("TB: flushes after idle: %0d", od_n_flush - f0);
		check(od_n_flush - f0 == ($test$plusargs("no_floppy") ? 1 : 2), "delayed FileFlush per dirty disk");
		f0 = od_n_flush;
		repeat (60000) @(posedge clk_sys);
		check(od_n_flush == f0, "no flush when nothing is dirty");

		// Halt and run again: the disks are asked for and presented again.
		host_cmd(16'h0101, 0, r);                         // CoreHalt
		host_cmd(16'h0100, 0, r);                         // CoreRun
		n0 = od_n_size;
		do @(posedge clk_sys); while (mount_count[0] < 2);
		wait_idle();
		check(mount_count[0] == 2 && mounted_size[0] == HD_SIZE, "re-mount after halt/run");
		read_check(0, 0, 32'd101, "hd written sector after re-mount");

		$display("TB: commands: %0d GetSize, %0d Read (%0d B), %0d Write (%0d B), %0d Flush, %0d bad; blockdev errors %0d",
		         od_n_size, od_n_read, od_bytes_read, od_n_write, od_bytes_written, od_n_flush, od_n_bad, dbg_cc[31:24]);
		check(od_n_bad == 0, "no unexpected host commands");
		check(dbg_cc[31:24] == 0, "no blockdev errors");
		if (errors == 0) $display("TB PASS");
		else             $display("TB FAIL: %0d check(s) failed", errors);
		$finish;
	end

	initial begin
		#(64'd2_000_000_000_000);
		$display("TB FAIL: timeout (blockdev state %0d, c2_req %0d)", bd.st, c2_req);
		$finish;
	end

endmodule

`default_nettype wire
