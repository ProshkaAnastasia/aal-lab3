module cordic_atan2_csr (
    input  logic        clk,
    input  logic        rst,
    input  logic        req,
    input  logic        we,
    input  logic [31:0] addr,
    input  logic [31:0] wdata,
    output logic        resp,
    output logic [31:0] rdata
);

    localparam logic [31:0] X_ADDR     = 32'h0000_0100;
    localparam logic [31:0] Y_ADDR     = 32'h0000_0104;
    localparam logic [31:0] CTRL_ADDR  = 32'h0000_0108;
    localparam logic [31:0] ANGLE_ADDR = 32'h0000_010C;

    localparam logic signed [33:0] PI     = 34'sd1686629713;
    localparam logic signed [33:0] TWO_PI = 34'sd3373259426;

    typedef enum logic [1:0] {IDLE, VECTORING, NORMALIZE} state_t;
    state_t state;

    logic [31:0] x_arg, y_arg, result;
    logic busy, done, zero_vector;
    logic [4:0] iteration;
    logic signed [33:0] x, y, angle, normalized;

    wire signed [33:0] x_input = {{2{x_arg[31]}}, x_arg};
    wire signed [33:0] y_input = {{2{y_arg[31]}}, y_arg};
    wire signed [33:0] x_shift = x >>> iteration;
    wire signed [33:0] y_shift = y >>> iteration;

    // round(atan(2**(-i)) * 2**29)
    function automatic logic signed [33:0] atan_q29(input logic [4:0] i);
        case (i)
            5'd0:  atan_q29 = 34'sd421657428;
            5'd1:  atan_q29 = 34'sd248918915;
            5'd2:  atan_q29 = 34'sd131521918;
            5'd3:  atan_q29 = 34'sd66762579;
            5'd4:  atan_q29 = 34'sd33510843;
            5'd5:  atan_q29 = 34'sd16771758;
            5'd6:  atan_q29 = 34'sd8387925;
            5'd7:  atan_q29 = 34'sd4194219;
            5'd8:  atan_q29 = 34'sd2097141;
            5'd9:  atan_q29 = 34'sd1048575;
            5'd10: atan_q29 = 34'sd524288;
            5'd11: atan_q29 = 34'sd262144;
            5'd12: atan_q29 = 34'sd131072;
            5'd13: atan_q29 = 34'sd65536;
            5'd14: atan_q29 = 34'sd32768;
            5'd15: atan_q29 = 34'sd16384;
            5'd16: atan_q29 = 34'sd8192;
            5'd17: atan_q29 = 34'sd4096;
            5'd18: atan_q29 = 34'sd2048;
            5'd19: atan_q29 = 34'sd1024;
            5'd20: atan_q29 = 34'sd512;
            5'd21: atan_q29 = 34'sd256;
            5'd22: atan_q29 = 34'sd128;
            5'd23: atan_q29 = 34'sd64;
            5'd24: atan_q29 = 34'sd32;
            5'd25: atan_q29 = 34'sd16;
            5'd26: atan_q29 = 34'sd8;
            5'd27: atan_q29 = 34'sd4;
            5'd28: atan_q29 = 34'sd2;
            5'd29: atan_q29 = 34'sd1;
            5'd30: atan_q29 = 34'sd0;
            5'd31: atan_q29 = 34'sd0;
            default: atan_q29 = '0;
        endcase
    endfunction

    assign busy = (state != IDLE);

    always_comb begin
        normalized = angle;
        if (angle > PI)
            normalized = angle - TWO_PI;
        else if (angle < -PI)
            normalized = angle + TWO_PI;
    end

    // Регистры UDM и ответ на чтение.
    always_ff @(posedge clk) begin
        if (rst) begin
            resp <= 1'b0;
            rdata <= '0;
            x_arg <= '0;
            y_arg <= '0;
        end else begin
            resp <= 1'b0;

            if (req && we) begin
                case (addr)
                    X_ADDR: x_arg <= wdata;
                    Y_ADDR: y_arg <= wdata;
                    default: ;
                endcase
            end

            if (req && !we) begin
                resp <= 1'b1;
                case (addr)
                    X_ADDR:     rdata <= x_arg;
                    Y_ADDR:     rdata <= y_arg;
                    CTRL_ADDR:  rdata <= {30'b0, done, busy};
                    ANGLE_ADDR: rdata <= result;
                    default: begin
                        resp <= 1'b0;
                        rdata <= '0;
                    end
                endcase
            end
        end
    end

    // Автомат и вычислительный тракт CORDIC.
    always_ff @(posedge clk) begin
        if (rst) begin
            state <= IDLE;
            done <= 1'b0;
            result <= '0;
            zero_vector <= 1'b0;
            iteration <= '0;
            x <= '0;
            y <= '0;
            angle <= '0;
        end else begin
            case (state)
                IDLE: begin
                    if (req && we && addr == CTRL_ADDR && wdata[0]) begin
                        if (x_input < 0) begin
                            x <= -x_input;
                            y <= -y_input;
                            angle <= PI;
                        end else begin
                            x <= x_input;
                            y <= y_input;
                            angle <= '0;
                        end

                        done <= 1'b0;
                        zero_vector <= (x_input == 0 && y_input == 0);
                        iteration <= '0;
                        state <= VECTORING;
                    end
                end

                VECTORING: begin
                    if (y > 0) begin
                        x <= x + y_shift;
                        y <= y - x_shift;
                        angle <= angle + atan_q29(iteration);
                    end else begin
                        x <= x - y_shift;
                        y <= y + x_shift;
                        angle <= angle - atan_q29(iteration);
                    end

                    if (iteration == 5'd31)
                        state <= NORMALIZE;
                    else
                        iteration <= iteration + 1'b1;
                end

                NORMALIZE: begin
                    result <= zero_vector ? 32'b0 : normalized[31:0];
                    done <= 1'b1;
                    state <= IDLE;
                end

                default: state <= IDLE;
            endcase
        end
    end

endmodule