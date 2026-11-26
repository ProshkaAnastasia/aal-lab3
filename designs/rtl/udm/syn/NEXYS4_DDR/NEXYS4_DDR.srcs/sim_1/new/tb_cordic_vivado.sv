`timescale 1ns / 1ps

module tb_cordic_vivado;

    localparam logic [31:0] X_ADDR     = 32'h0000_0100;
    localparam logic [31:0] Y_ADDR     = 32'h0000_0104;
    localparam logic [31:0] CTRL_ADDR  = 32'h0000_0108;
    localparam logic [31:0] ANGLE_ADDR = 32'h0000_010C;

    localparam string MEM_FILE =
        "C:/Users/grosb/Vivado/aal-lab3/activecore-master/designs/rtl/udm/syn/NEXYS4_DDR/NEXYS4_DDR.srcs/sim_1/new/cordic_vectors.mem";

    logic clk = 1'b0;
    logic rst = 1'b1;
    logic req = 1'b0;
    logic we = 1'b0;
    logic [31:0] addr = '0;
    logic [31:0] wdata = '0;
    wire resp;
    wire [31:0] rdata;

    // Период 10 нс, частота 100 МГц.
    always #5 clk = ~clk;

    cordic_atan2_csr dut (
        .clk   (clk),
        .rst   (rst),
        .req   (req),
        .we    (we),
        .addr  (addr),
        .wdata (wdata),
        .resp  (resp),
        .rdata (rdata)
    );

    task automatic write_word(
        input logic [31:0] address,
        input logic [31:0] value
    );
        @(negedge clk);
        req   = 1'b1;
        we    = 1'b1;
        addr  = address;
        wdata = value;

        @(posedge clk);
        #1;
        req = 1'b0;
    endtask

    task automatic check_word(
        input logic [31:0] address,
        input logic [31:0] expected
    );
        @(negedge clk);
        req  = 1'b1;
        we   = 1'b0;
        addr = address;

        @(posedge clk);
        #1;
        if (resp !== 1'b1 || rdata !== expected)
            $fatal(1, "ADDR=%08h RESP=%b GOT=%08h EXPECTED=%08h",
                   address, resp, rdata, expected);

        req = 1'b0;
    endtask

    task automatic run_case(
        input integer test_number,
        input logic [31:0] x_value,
        input logic [31:0] y_value,
        input logic [31:0] expected_angle
    );
        $display("TEST %0d: X=%08h Y=%08h EXPECTED=%08h",
                 test_number, x_value, y_value, expected_angle);

        write_word(X_ADDR, x_value);
        write_word(Y_ADDR, y_value);

        // Такт 0: модуль принимает START.
        write_word(CTRL_ADDR, 32'd1);

        // Такт 1: BUSY=1, DONE=0.
        check_word(CTRL_ADDR, 32'd1);

        // Такты 2-32: вычисление продолжается.
        for (integer cycle = 2; cycle <= 32; cycle = cycle + 1) begin
            @(posedge clk);
            #1;
            if (dut.busy !== 1'b1 || dut.done !== 1'b0)
                $fatal(1, "Test %0d: early completion at clock %0d",
                       test_number, cycle);
        end

        // Такт 33: BUSY=0, DONE=1.
        @(posedge clk);
        #1;
        if (dut.busy !== 1'b0 || dut.done !== 1'b1)
            $fatal(1, "Test %0d: expected DONE at clock 33", test_number);

        check_word(CTRL_ADDR, 32'd2);
        check_word(ANGLE_ADDR, expected_angle);

        $display("PASS test %0d: ANGLE=%08h", test_number, rdata);
    endtask

    initial begin
        integer mem_fd;
        integer count;
        integer fields;
        string token;
        logic [95:0] vector_word;

        mem_fd = $fopen(MEM_FILE, "r");
        if (mem_fd == 0)
            $fatal(1, "Cannot open memory file: %s", MEM_FILE);

        repeat (2) @(negedge clk);
        rst = 1'b0;
        check_word(CTRL_ADDR, 32'd0);

        count = 0;
        fields = $fscanf(mem_fd, "%s", token);

        while (fields == 1) begin
            if (token.len() != 24)
                $fatal(1, "Vector %0d must contain 24 hex digits: %s",
                       count + 1, token);

            for (integer i = 0; i < 24; i = i + 1) begin
                if (!((token[i] >= "0" && token[i] <= "9") ||
                      (token[i] >= "a" && token[i] <= "f") ||
                      (token[i] >= "A" && token[i] <= "F")))
                    $fatal(1, "Invalid hex digit in vector %0d: %s",
                           count + 1, token);
            end

            if ($sscanf(token, "%h", vector_word) != 1)
                $fatal(1, "Cannot decode vector %0d: %s", count + 1, token);

            count = count + 1;
            run_case(
                count,
                vector_word[95:64],  // X
                vector_word[63:32],  // Y
                vector_word[31:0]    // Эталонный угол
            );

            fields = $fscanf(mem_fd, "%s", token);
        end

        if (!$feof(mem_fd))
            $fatal(1, "Error reading %s after vector %0d", MEM_FILE, count);

        $fclose(mem_fd);

        if (count == 0)
            $fatal(1, "Memory file is empty: %s", MEM_FILE);

        $display("PASS: %0d reference vectors; latency = 33 clocks", count);
        $finish;
    end

endmodule