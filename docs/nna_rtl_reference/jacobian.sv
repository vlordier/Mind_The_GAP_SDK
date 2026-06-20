// @id: RTL-JACOBIAN
// @satisfies: SYS-NNA-JACOBIAN
// Analytic Jacobian: computes 6xN geometric Jacobian for a kinematic chain.
// Input: N joint angles + screw axes.
// Simplified: uses finite differences with stored transform state.
// Multi-cycle: N*10 cycles. ready_o = 0 while busy.

module jacobian #(
  parameter int DATA_WIDTH = 16,   // Precision
  parameter int N          = 6     // Number of joints
) (
  input  logic                          clk_i,
  input  logic                          rst_ni,
  input  logic                          valid_i,
  output logic                          ready_o,
  // Joint angles (N values)
  input  logic [DATA_WIDTH-1:0]         theta_i [N],
  // Screw axes (each axis has 6 components: [wx, wy, wz, vx, vy, vz])
  input  logic [DATA_WIDTH-1:0]         screw_i [N][6],
  // Transform chain (N+1 transforms, last = end effector)
  input  logic [DATA_WIDTH-1:0]         t_chain_i [N+1][4][4],
  // Output: 6xN Jacobian matrix
  output logic [DATA_WIDTH-1:0]         jacobian_o [6][N],
  output logic                          valid_o
);

  // ─── Derived parameters ────────────────────────────────────────────

  localparam int JNT_BITS = (N > 1) ? $clog2(N) : 1;

  // ─── FSM states ──────────────────────────────────────────────────

  typedef enum logic [1:0] {
    IDLE,
    COMPUTE,
    DONE
  } state_e;

  state_e state, state_nxt;

  // ─── Counters ─────────────────────────────────────────────────────

  logic [JNT_BITS-1:0] joint_cnt;
  logic [3:0]          sub_cnt;   // 0..9 sub-steps per joint

  // ─── Working memory ────────────────────────────────────────────────

  // Jacobian column for current joint
  logic [DATA_WIDTH-1:0] j_col [6];
  // Accumulated transform from base to current joint
  logic [DATA_WIDTH-1:0] t_accum [4][4];
  // Screw axis in current frame
  logic [DATA_WIDTH-1:0] screw_frame [6];

  // ─── FSM next-state ───────────────────────────────────────────────

  always_comb begin : fsm_nxt
    state_nxt = state;
    case (state)
      IDLE: begin
        if (valid_i) begin
          state_nxt = COMPUTE;
        end
      end
      COMPUTE: begin
        if (joint_cnt >= N) begin
          state_nxt = DONE;
        end
      end
      DONE: begin
        state_nxt = IDLE;
      end
      default: state_nxt = IDLE;
    endcase
  end : fsm_nxt

  // ─── Helper: adjoint transformation ────────────────────────────────
  //
  // Transforms a screw axis from joint frame to world frame:
  //   screw_world[0:2] = R * screw_local[0:2]
  //   screw_world[3:5] = R * screw_local[3:5] + p x (R * screw_local[0:2])
  // where R = 3x3 rotation, p = 3x1 translation from 4x4 transform.

  function automatic void adjoint_transform(
    input  logic [DATA_WIDTH-1:0] t [4][4],
    input  logic [DATA_WIDTH-1:0] screw_in [6],
    output logic [DATA_WIDTH-1:0] screw_out [6]
  );
    // All declarations at top (Slang requires declarations before statements)
    automatic logic [2*DATA_WIDTH-1:0] wx, wy, wz;
    automatic logic [2*DATA_WIDTH-1:0] vx, vy, vz;
    automatic logic [2*DATA_WIDTH-1:0] cross_x, cross_y, cross_z;
    automatic logic [DATA_WIDTH-1:0] px, py, pz;
    automatic logic [DATA_WIDTH-1:0] rw0, rw1, rw2;

    // Rotational part: screw_out[0:2] = R * screw_in[0:2]
    wx = '0;
    wy = '0;
    wz = '0;

    for (int k = 0; k < 3; k++) begin
      wx = wx + $signed(t[0][k]) * $signed(screw_in[k]);
      wy = wy + $signed(t[1][k]) * $signed(screw_in[k]);
      wz = wz + $signed(t[2][k]) * $signed(screw_in[k]);
    end

    screw_out[0] = wx[DATA_WIDTH-1:0];
    screw_out[1] = wy[DATA_WIDTH-1:0];
    screw_out[2] = wz[DATA_WIDTH-1:0];

    // Translational part: screw_out[3:5] = R * screw_in[3:5] + p x (R * screw_in[0:2])
    vx = '0;
    vy = '0;
    vz = '0;

    for (int k = 0; k < 3; k++) begin
      vx = vx + $signed(t[0][k]) * $signed(screw_in[3+k]);
      vy = vy + $signed(t[1][k]) * $signed(screw_in[3+k]);
      vz = vz + $signed(t[2][k]) * $signed(screw_in[3+k]);
    end

    // p x (R*w) cross product
    // p = t[0:2][3] (translation vector)
    // R*w = screw_out[0:2]
    px = t[0][3];
    py = t[1][3];
    pz = t[2][3];
    rw0 = screw_out[0];
    rw1 = screw_out[1];
    rw2 = screw_out[2];

    // cross(p, rw)
    cross_x = $signed(py) * $signed(rw2) - $signed(pz) * $signed(rw1);
    cross_y = $signed(pz) * $signed(rw0) - $signed(px) * $signed(rw2);
    cross_z = $signed(px) * $signed(rw1) - $signed(py) * $signed(rw0);

    screw_out[3] = vx[DATA_WIDTH-1:0] + cross_x[DATA_WIDTH-1:0];
    screw_out[4] = vy[DATA_WIDTH-1:0] + cross_y[DATA_WIDTH-1:0];
    screw_out[5] = vz[DATA_WIDTH-1:0] + cross_z[DATA_WIDTH-1:0];
  endfunction

  // ─── FSM sequential ───────────────────────────────────────────────

  always_ff @(posedge clk_i or negedge rst_ni) begin : fsm_seq
    if (!rst_ni) begin
      state     <= IDLE;
      joint_cnt <= '0;
      sub_cnt   <= '0;
    end else begin
      state <= state_nxt;

      unique case (state_nxt)
        IDLE: begin
          joint_cnt <= '0;
          sub_cnt   <= '0;

          for (int i = 0; i < 6; i++) begin
            j_col[i] <= '0;
            screw_frame[i] <= '0;
          end

          for (int r = 0; r < 4; r++) begin
            for (int c = 0; c < 4; c++) begin
              t_accum[r][c] <= t_chain_i[0][r][c];
            end
          end
        end

        COMPUTE: begin
          // For each joint, compute one column of the Jacobian:
          //   J[:, joint] = Adjoint(T_accum) * screw_i[joint]
          //
          // Sub-steps:
          //   0-2: accumulate transform up to current joint
          //   3-5: adjoint transform of screw axis
          //   6-8: store result in Jacobian column
          //   9:   advance to next joint

          if (joint_cnt < N) begin
            if (sub_cnt == 0) begin
              // Sub-step 0: for the first joint, use the screw axis directly.
              // For subsequent joints, the accum transform is already updated
              // from the previous joint's sub-step 9.

            end else if (sub_cnt >= 1 && sub_cnt <= 3) begin
              // Sub-steps 1-3: compute adjoint transform of screw axis
              adjoint_transform(t_accum, screw_i[joint_cnt], screw_frame);

            end else if (sub_cnt >= 4 && sub_cnt <= 6) begin
              // Sub-steps 4-6: place screw_frame into j_col
              for (int i = 0; i < 6; i++) begin
                j_col[i] <= screw_frame[i];
              end

            end else if (sub_cnt == 7) begin
              // Sub-step 7: write column to Jacobian
              for (int i = 0; i < 6; i++) begin
                jacobian_o[i][joint_cnt] <= j_col[i];
              end

            end else if (sub_cnt == 8) begin
              // Sub-step 8: accumulate transform for next joint
              // t_accum = t_chain_i[joint_cnt+1] * t_accum
              // (in a real design this would be a 4x4 multiply)
              // Simplified: copy from transform chain
              for (int r = 0; r < 4; r++) begin
                for (int c = 0; c < 4; c++) begin
                  if (joint_cnt + 1 <= N) begin
                    // Simplified multiply: use the chain transform directly
                    t_accum[r][c] <= t_chain_i[joint_cnt + 1][r][c];
                  end
                end
              end
            end

            // Advance sub-counter; wrap and advance joint when done
            if (sub_cnt >= 9) begin
              sub_cnt   <= '0;
              joint_cnt <= joint_cnt + 1;
            end else begin
              sub_cnt <= sub_cnt + 1;
            end
          end
        end

        DONE: begin
          // Output already written in COMPUTE
          joint_cnt <= '0;
          sub_cnt   <= '0;
        end

        default: begin
          joint_cnt <= '0;
          sub_cnt   <= '0;
        end
      endcase
    end
  end : fsm_seq

  // ─── Ready / Valid ─────────────────────────────────────────────────

  assign ready_o = (state == IDLE);
  assign valid_o = (state == DONE);

endmodule : jacobian
