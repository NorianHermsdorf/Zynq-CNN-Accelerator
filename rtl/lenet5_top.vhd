library IEEE;
use IEEE.STD_LOGIC_1164.ALL;
use IEEE.NUMERIC_STD.ALL;
use WORK.package_of_types.all;

entity lenet5_top is
    Generic(
        CONSTANT BRAM_PSUM_WIDTH: INTEGER := 32
    );
    Port (
        clk      : in  std_logic;
        start    : in  std_logic;
        rst      : in  std_logic;
        busy     : out std_logic;
        done     : out std_logic;
        
        -- BRAM PESOS
        w_addr : out std_logic_vector(ADDR_W_WIDTH-1 downto 0);
        w_din  : in  std_logic_vector(BRAM_WIDTH-1 downto 0);
          
        -- BRAM A
        a_addr : out std_logic_vector(ADDR_AB_WIDTH-1 downto 0);
        a_din  : in  std_logic_vector(BRAM_WIDTH-1 downto 0);
        a_dout : out std_logic_vector(BRAM_WIDTH-1 downto 0);
        a_we   : out std_logic_vector(WE_WIDTH-1 downto 0);
        
        -- BRAM B
        b_addr : out std_logic_vector(ADDR_AB_WIDTH-1 downto 0);
        b_din  : in  std_logic_vector(BRAM_WIDTH-1 downto 0);
        b_dout : out std_logic_vector(BRAM_WIDTH-1 downto 0);
        b_we   : out std_logic_vector(WE_WIDTH-1 downto 0);
        
        -- BRAM BUFFER DE SOMAS PARCIAIS
        ps_wr_addr : out std_logic_vector(ADDR_PSUM_WIDTH-1 downto 0);
        ps_wr_dout : out std_logic_vector(BRAM_PSUM_WIDTH-1 downto 0);
        ps_wr_we   : out std_logic_vector(PSUM_WE_WIDTH-1 downto 0);
        
        ps_rd_addr : out std_logic_vector(ADDR_PSUM_WIDTH-1 downto 0);
        ps_rd_din  : in  std_logic_vector(BRAM_PSUM_WIDTH-1 downto 0);
        ps_rd_en   : out std_logic;
        
        cycle_counter : out std_logic_vector(29 downto 0)
        
    );
end lenet5_top;

architecture Behavioral of lenet5_top is
    CONSTANT LANES : integer := 16;
    CONSTANT CONV_KERNEL : INTEGER := 5;
    CONSTANT POOL_KERNEL : INTEGER := 2;
    
    signal sig_accumulate : std_logic;
    signal sig_psum       : long_slv_array(1 TO PARALLEL_FILTERS); 
    signal sig_window     : slv_array(1 to KERNEL * KERNEL);
    signal sig_weights    : slv_matrix_array(1 TO PARALLEL_FILTERS);
    signal sig_result     : long_slv_array(1 TO PARALLEL_FILTERS);
    
    signal sig_step_en   : std_logic;
    signal sig_clear     : std_logic;
    signal sig_last      : std_logic;
    signal sig_lane_en   : std_logic_vector(1 to LANES);
    signal sig_x_in      : std_logic_vector(DATA_WIDTH-1 downto 0);
    signal sig_w_in      : slv_array(1 to LANES);
    signal sig_bias_in   : slv_array(1 to LANES);
    
    signal sig_mac_result           : long_slv_array(1 to LANES);
    signal sig_mac_result_valid     : std_logic;
    
    signal sig_pool_result  : std_logic_vector(DATA_WIDTH-1 downto 0);
    
    signal sig_rq_shift     :  shift_array(1 to RQ_LANES);
    signal sig_rq_scale     :  scale_array(1 to RQ_LANES); 
    signal sig_rq_activation:  std_logic;
    signal sig_rq_bias      :  long_slv_array(1 to RQ_LANES);
    signal sig_rq_acc       :  long_slv_array(1 to RQ_LANES);
    signal sig_rq_result     : slv_array(1 to RQ_LANES);
    
    signal sig_lb_rst           : std_logic;    
    signal sig_lb_cfg_kernel    : integer range 2 to 5;
    signal sig_lb_cfg_stride    : integer range 1 to 2;  
    signal sig_lb_cfg_img_width : integer range 1 to 32;      
    signal sig_lb_pixel_in      : std_logic_vector(DATA_WIDTH - 1 downto 0);   
    signal sig_lb_pixel_valid   : std_logic;      
    signal sig_lb_win_valid     : std_logic;
    signal sig_lb_window_5x5    : slv_array(1 to CONV_KERNEL*CONV_KERNEL);
    signal sig_lb_window_2x2    : slv_array(1 to POOL_KERNEL*POOL_KERNEL);
    
    signal start_layer : std_logic_vector(7 downto 0);
    signal layer_sel   : integer range 1 to 7 := 1;
    
    signal FILTER_BASE : unsigned(ADDR_W_WIDTH-1 downto 0);
    signal IN_BASE     : unsigned(ADDR_AB_WIDTH-1 downto 0);
    signal OUT_BASE    : unsigned(ADDR_AB_WIDTH-1 downto 0);
    type ctrl_bram is record
        
        done       : std_logic;
        busy       : std_logic;
        w_addr     : std_logic_vector(ADDR_W_WIDTH-1 downto 0);
        a_addr     : std_logic_vector(ADDR_AB_WIDTH-1 downto 0);
        a_dout     : std_logic_vector(BRAM_WIDTH-1 downto 0);
        a_we       : std_logic_vector(WE_WIDTH-1 downto 0);
        b_addr     : std_logic_vector(ADDR_AB_WIDTH-1 downto 0);
        b_dout     : std_logic_vector(BRAM_WIDTH-1 downto 0);
        b_we       : std_logic_vector(WE_WIDTH-1 downto 0);
        ps_wr_addr : std_logic_vector(ADDR_PSUM_WIDTH-1 downto 0);
        ps_wr_dout : std_logic_vector(BRAM_PSUM_WIDTH-1 downto 0);
        ps_wr_we   : std_logic_vector(PSUM_WE_WIDTH-1 downto 0);
        ps_rd_addr : std_logic_vector(ADDR_PSUM_WIDTH-1 downto 0);
        ps_rd_en   : std_logic;
    end record;
    
    type conv_datapath_ctrl is record
        accumulate : std_logic;
        psum    : long_slv_array(1 TO PARALLEL_FILTERS); 
        window  : slv_array(1 to KERNEL * KERNEL);
        weights : slv_matrix_array(1 TO PARALLEL_FILTERS);
    end record;
    
    type mac_datapath_ctrl is record
        step_en   : std_logic;
        clear     : std_logic;
        last      : std_logic;
        lane_en   : std_logic_vector(1 to LANES);
        x_in      : std_logic_vector(DATA_WIDTH-1 downto 0);
        w_in      : slv_array(1 to LANES);

    end record;
    
    type requant_ctrl is record
        rq_acc        :  long_slv_array(1 to RQ_LANES);
        rq_bias       :  long_slv_array(1 to RQ_LANES);
        rq_activation :  std_logic;
        rq_shift      : shift_array(1 to RQ_LANES);
        rq_scale      : scale_array(1 to RQ_LANES);   
    end record;
    
    type line_buffer_ctrl is record
        rst           : std_logic;
        cfg_kernel    : integer range 2 to 5;
        cfg_stride    : integer range 1 to 2;
        cfg_img_width : integer range 1 to 32;
        pixel_in      : std_logic_vector(DATA_WIDTH - 1 downto 0);
        pixel_valid   : std_logic;
    end record;
    
    type ctrl_bus_array is array(1 to 7) of ctrl_bram;
    signal ctrl_bus : ctrl_bus_array;
    
    type ctrl_conv_datapath_array is array(1 to 2) of conv_datapath_ctrl;
    signal conv_datapath_mux : ctrl_conv_datapath_array;
    
    type ctrl_max_datapath_array is array(1 to 3) of mac_datapath_ctrl;
    signal mac_datapath_mux : ctrl_max_datapath_array;
    
    type ctrl_requant_array is array(1 to 5) of requant_ctrl;
    signal requant_mux : ctrl_requant_array;
    
    type ctrl_line_buffer_array is array(1 to 4) of line_buffer_ctrl;
    signal line_buffer_mux : ctrl_line_buffer_array;
    
    type states is (IDLE, CONV1, POOL2, CONV3, POOL4, FC5, FC6, FC7, DONE_LENET);
    signal state: states;
    
    signal counter: unsigned(29 downto 0);
    
begin
    -- Roteamento das BRAMs
    w_addr     <= ctrl_bus(layer_sel).w_addr;
    a_addr     <= ctrl_bus(layer_sel).a_addr;
    a_dout     <= ctrl_bus(layer_sel).a_dout;
    a_we       <= ctrl_bus(layer_sel).a_we;
    b_addr     <= ctrl_bus(layer_sel).b_addr;
    b_dout     <= ctrl_bus(layer_sel).b_dout;
    b_we       <= ctrl_bus(layer_sel).b_we;
    ps_wr_addr <= ctrl_bus(layer_sel).ps_wr_addr;
    ps_wr_dout <= ctrl_bus(layer_sel).ps_wr_dout;
    ps_wr_we   <= ctrl_bus(layer_sel).ps_wr_we;
    ps_rd_addr <= ctrl_bus(layer_sel).ps_rd_addr;
    ps_rd_en   <= ctrl_bus(layer_sel).ps_rd_en;   
    
    -- Multiplexador do Datapath CONV
    sig_weights <= conv_datapath_mux(1).weights when layer_sel = 1 else 
                   conv_datapath_mux(2).weights when layer_sel = 3 else 
                   (others => (others => (others => '0')));
                   
    sig_accumulate <= conv_datapath_mux(1).accumulate when layer_sel = 1 else 
                     conv_datapath_mux(2).accumulate when layer_sel = 3 else 
                     '0';
                   
    sig_psum       <= conv_datapath_mux(1).psum  when layer_sel = 1 else 
                     conv_datapath_mux(2).psum  when layer_sel = 3 else 
                    (others => (others => '0'));
                    
    -- Multiplexador do Datapath MAC (FC5, FC6, FC7)
    sig_step_en   <= mac_datapath_mux(1).step_en   when layer_sel = 5 else
                     mac_datapath_mux(2).step_en   when layer_sel = 6 else
                     mac_datapath_mux(3).step_en   when layer_sel = 7 else '0';
                     
    sig_clear <= mac_datapath_mux(1).clear when layer_sel = 5 else
                     mac_datapath_mux(2).clear when layer_sel = 6 else
                     mac_datapath_mux(3).clear when layer_sel = 7 else '0';
                     
    sig_last      <= mac_datapath_mux(1).last      when layer_sel = 5 else
                     mac_datapath_mux(2).last      when layer_sel = 6 else
                     mac_datapath_mux(3).last      when layer_sel = 7 else '0';
                     
    sig_lane_en   <= mac_datapath_mux(1).lane_en   when layer_sel = 5 else
                     mac_datapath_mux(2).lane_en   when layer_sel = 6 else
                     mac_datapath_mux(3).lane_en   when layer_sel = 7 else (others => '0');
                     
    sig_x_in      <= mac_datapath_mux(1).x_in      when layer_sel = 5 else
                     mac_datapath_mux(2).x_in      when layer_sel = 6 else
                     mac_datapath_mux(3).x_in      when layer_sel = 7 else (others => '0');
                     
    sig_w_in      <= mac_datapath_mux(1).w_in      when layer_sel = 5 else
                     mac_datapath_mux(2).w_in      when layer_sel = 6 else
                     mac_datapath_mux(3).w_in      when layer_sel = 7 else (others => (others => '0'));               
    
    sig_rq_shift <= requant_mux(1).rq_shift when layer_sel = 1 else
                    requant_mux(2).rq_shift when layer_sel = 3 else
                    requant_mux(3).rq_shift when layer_sel = 5 else
                    requant_mux(4).rq_shift when layer_sel = 6 else
                    requant_mux(5).rq_shift when layer_sel = 7 else
                    (others => 0);

    sig_rq_scale <= requant_mux(1).rq_scale when layer_sel = 1 else
                    requant_mux(2).rq_scale when layer_sel = 3 else
                    requant_mux(3).rq_scale when layer_sel = 5 else
                    requant_mux(4).rq_scale when layer_sel = 6 else
                    requant_mux(5).rq_scale when layer_sel = 7 else
                    (others => (others => '0'));

    sig_rq_acc <= requant_mux(1).rq_acc when layer_sel = 1 else
                  requant_mux(2).rq_acc when layer_sel = 3 else
                  requant_mux(3).rq_acc when layer_sel = 5 else
                  requant_mux(4).rq_acc when layer_sel = 6 else
                  requant_mux(5).rq_acc when layer_sel = 7 else
                  (others => (others => '0'));

    sig_rq_bias <= requant_mux(1).rq_bias when layer_sel = 1 else
                   requant_mux(2).rq_bias when layer_sel = 3 else
                   requant_mux(3).rq_bias when layer_sel = 5 else
                   requant_mux(4).rq_bias when layer_sel = 6 else
                   requant_mux(5).rq_bias when layer_sel = 7 else
                   (others => (others => '0'));

    sig_rq_activation <= requant_mux(1).rq_activation when layer_sel = 1 else
                         requant_mux(2).rq_activation when layer_sel = 3 else
                         requant_mux(3).rq_activation when layer_sel = 5 else
                         requant_mux(4).rq_activation when layer_sel = 6 else
                         requant_mux(5).rq_activation when layer_sel = 7 else
                         '0';
    
    sig_lb_rst <= line_buffer_mux(1).rst when layer_sel = 1 else
                  line_buffer_mux(2).rst when layer_sel = 2 else
                  line_buffer_mux(3).rst when layer_sel = 3 else
                  line_buffer_mux(4).rst when layer_sel = 4 else
                  '0';
                            
    sig_lb_cfg_kernel <= line_buffer_mux(1).cfg_kernel when layer_sel = 1 else
                         line_buffer_mux(2).cfg_kernel when layer_sel = 2 else
                         line_buffer_mux(3).cfg_kernel when layer_sel = 3 else  
                         line_buffer_mux(4).cfg_kernel when layer_sel = 4 else
                         CONV_KERNEL;
                              
    sig_lb_cfg_stride <= line_buffer_mux(1).cfg_stride when layer_sel = 1 else
                         line_buffer_mux(2).cfg_stride when layer_sel = 2 else
                         line_buffer_mux(3).cfg_stride when layer_sel = 3 else
                         line_buffer_mux(4).cfg_stride when layer_sel = 4 else
                         1;
                         
    sig_lb_cfg_img_width <= line_buffer_mux(1).cfg_img_width when layer_sel = 1 else
                            line_buffer_mux(2).cfg_img_width when layer_sel = 2 else   
                            line_buffer_mux(3).cfg_img_width when layer_sel = 3 else   
                            line_buffer_mux(4).cfg_img_width when layer_sel = 4 else   
                            32;    
    sig_lb_pixel_in  <= line_buffer_mux(1).pixel_in when layer_sel = 1 else
                        line_buffer_mux(2).pixel_in when layer_sel = 2 else
                        line_buffer_mux(3).pixel_in when layer_sel = 3 else
                        line_buffer_mux(4).pixel_in when layer_sel = 4 else
                        (others => '0'); 
                           
    sig_lb_pixel_valid <= line_buffer_mux(1).pixel_valid when layer_sel = 1 else
                          line_buffer_mux(2).pixel_valid when layer_sel = 2 else
                          line_buffer_mux(3).pixel_valid when layer_sel = 3 else
                          line_buffer_mux(4).pixel_valid when layer_sel = 4 else
                          '0';
                                   
                                  
    process(clk)
        begin
            if(rising_edge(clk)) then
            
                if(rst = '1') then
                    state <= IDLE;
                    layer_sel <= 1;
                    done <= '0';
                    busy <= '0';
                    start_layer <= (others => '0');
                else
                    case state is
                        when IDLE =>
                            done <= '0';
                            busy <= '0';
                            start_layer <= (others => '0'); 
                            
                            if(start = '1') then
                                busy <= '1';
                                state <= CONV1;
                            end if;  
                            
                        when CONV1 => --C1
                            start_layer <= "00000010";
                            layer_sel   <= 1;
                            FILTER_BASE <= to_unsigned(0, ADDR_W_WIDTH);
                            IN_BASE     <= to_unsigned(0, ADDR_AB_WIDTH);
                            OUT_BASE    <= to_unsigned(0, ADDR_AB_WIDTH);
                            
                            if(ctrl_bus(1).done = '1') then
                                start_layer <= (others => '0');
                                state <= POOL2; 
                            end if;
                            
                        when POOL2 => --S2
                            start_layer <= "00000100";
                            layer_sel   <= 2;
                            FILTER_BASE <= to_unsigned(0, ADDR_W_WIDTH);
                            IN_BASE     <= to_unsigned(0, ADDR_AB_WIDTH);
                            OUT_BASE    <= to_unsigned(0, ADDR_AB_WIDTH);
                            
                            if(ctrl_bus(2).done = '1') then
                                start_layer <= (others => '0');
                                state <= CONV3; 
                            end if;
                            
                        when CONV3 => --C3
                            start_layer <= "00001000";
                            layer_sel   <= 3;
                            
                            FILTER_BASE <= to_unsigned(38, ADDR_W_WIDTH);
                            IN_BASE     <= to_unsigned(0, ADDR_AB_WIDTH);
                            OUT_BASE    <= to_unsigned(0, ADDR_AB_WIDTH);
                            
                            if(ctrl_bus(3).done = '1') then
                                start_layer <= (others => '0');
                                state <= POOL4; 
                            end if;
                            
                        when POOL4 => -- S4
                            start_layer <= "00010000";
                            layer_sel   <= 4;
                            
                            FILTER_BASE <= to_unsigned(0, ADDR_W_WIDTH);
                            IN_BASE     <= to_unsigned(0, ADDR_AB_WIDTH);
                            OUT_BASE    <= to_unsigned(0, ADDR_AB_WIDTH);
                            
                            if(ctrl_bus(4).done = '1') then
                                start_layer <= (others => '0');
                                state <= FC5; 
                            end if;
                            
                        when FC5 => --FC5                       
                            start_layer <= "00100000";
                            layer_sel   <= 5;
                            
                            FILTER_BASE <= to_unsigned(234, ADDR_W_WIDTH);
                            IN_BASE     <= to_unsigned(0, ADDR_AB_WIDTH);
                            OUT_BASE    <= to_unsigned(0, ADDR_AB_WIDTH);
                            
                            if(ctrl_bus(5).done = '1') then
                                start_layer <= (others => '0');
                                state <= FC6; 
                            end if;
                            
                        when FC6 => --FC6                           
                            start_layer <= "01000000";
                            layer_sel   <= 6;
                            
                            FILTER_BASE <= to_unsigned(3464, ADDR_W_WIDTH);
                            IN_BASE     <= to_unsigned(0, ADDR_AB_WIDTH);
                            OUT_BASE    <= to_unsigned(0, ADDR_AB_WIDTH);
                            
                            if(ctrl_bus(6).done = '1') then
                                start_layer <= (others => '0');
                                state <= FC7; 
                            end if;
                            
                        when FC7 => --FC7
                            start_layer <= "10000000";
                            layer_sel   <= 7;
                            
                            FILTER_BASE <= to_unsigned(4205, ADDR_W_WIDTH);
                            IN_BASE     <= to_unsigned(0, ADDR_AB_WIDTH);
                            OUT_BASE    <= to_unsigned(0, ADDR_AB_WIDTH);
                            
                            if(ctrl_bus(7).done = '1') then
                                start_layer <= (others => '0');
                                done <= '1';
                                state <= DONE_LENET; 
                            end if;
                                 
                        when DONE_LENET =>
                            if(start = '0') then
                                state <= IDLE;
                            end if;
                    end case;
                end if;
            end if;
    end process;
    
    process(clk)
        begin
            if(rising_edge(clk)) then
                if(state = IDLE) then
                    counter <= (others => '0');
                elsif(state = DONE_LENET) then
                    cycle_counter <= std_logic_vector(counter);
                else
                    counter <= counter + 1;
                end if;
            end if;
    end process;

    layer_c1: entity work.conv_control
        generic map(
            IMG_WIDTH        => 32,
            IMG_HEIGHT       => 32,
            KERNEL           => 5,
            STRIDE           => 1,
            CHANNELS         => 3,
            FILTERS          => 6,
            ACTIVATION       => "RELU",
            SHIFT            => (25, 24, 24, 25, 24, 24, others => 0),
            SCALE            => (20751, 18403, 14550, 22265, 17962, 23039, others => 0),
            PARALLEL_FILTERS => PARALLEL_FILTERS
        )
        port map(
            clk           => clk,
            rst           => rst,
            start         => start_layer(1),
            busy          => ctrl_bus(1).busy,
            done          => ctrl_bus(1).done,
            
            FILTER_BASE   => FILTER_BASE,
            IN_BASE       => IN_BASE,
            OUT_BASE      => OUT_BASE,
            
            w_rd_addr     => ctrl_bus(1).w_addr,
            w_rd_din      => w_din,
             
            x_rd_addr     => ctrl_bus(1).a_addr,
            x_rd_din      => a_din,
            
            y_wr_addr     => ctrl_bus(1).b_addr,
            y_wr_dout     => ctrl_bus(1).b_dout,
            y_wr_we       => ctrl_bus(1).b_we,
            
            ps_wr_addr    => ctrl_bus(1).ps_wr_addr,
            ps_wr_dout    => ctrl_bus(1).ps_wr_dout,
            ps_wr_we      => ctrl_bus(1).ps_wr_we,
        
            ps_rd_addr    => ctrl_bus(1).ps_rd_addr,
            ps_rd_din     => ps_rd_din,
            ps_rd_en      => ctrl_bus(1).ps_rd_en,
            
            dp_accumulate   => conv_datapath_mux(1).accumulate ,
            dp_psum         => conv_datapath_mux(1).psum,
            dp_filter       => conv_datapath_mux(1).weights,
            dp_result       => sig_result,
            
            rq_acc        => requant_mux(1).rq_acc,
            rq_bias       => requant_mux(1).rq_bias,
            rq_result     => sig_rq_result,
            rq_activation => requant_mux(1).rq_activation,
            rq_shift      => requant_mux(1).rq_shift,
            rq_scale      => requant_mux(1).rq_scale,
            
            lb_reset         => line_buffer_mux(1).rst,
            lb_cfg_kernel    => line_buffer_mux(1).cfg_kernel ,
            lb_cfg_stride    => line_buffer_mux(1).cfg_stride,
            lb_cfg_img_width => line_buffer_mux(1).cfg_img_width, 
            lb_pixel_out     => line_buffer_mux(1).pixel_in,
            lb_pixel_valid   => line_buffer_mux(1).pixel_valid,
            lb_win_valid     => sig_lb_win_valid
        );
        
        layer_s2: entity work.pool_layer
        generic map(
            IMG_WIDTH  => 28,
            IMG_HEIGHT => 28,
            KERNEL     => 2,
            STRIDE     => 2,
            CHANNELS   => 6
        )
        port map(
            clk       => clk,
            rst       => rst,
            start     => start_layer(2),
            busy      => ctrl_bus(2).busy,
            done      => ctrl_bus(2).done,
            
            IN_BASE   => IN_BASE,
            OUT_BASE  => OUT_BASE,  
               
            x_rd_addr => ctrl_bus(2).b_addr,
            x_rd_din  => b_din,
            
            y_wr_addr => ctrl_bus(2).a_addr,
            y_wr_dout => ctrl_bus(2).a_dout,
            y_wr_we   => ctrl_bus(2).a_we,
            
            dp_result        => sig_pool_result,
            
            lb_reset         => line_buffer_mux(2).rst,
            lb_cfg_kernel    => line_buffer_mux(2).cfg_kernel ,
            lb_cfg_stride    => line_buffer_mux(2).cfg_stride,
            lb_cfg_img_width => line_buffer_mux(2).cfg_img_width, 
            lb_pixel_out     => line_buffer_mux(2).pixel_in,
            lb_pixel_valid   => line_buffer_mux(2).pixel_valid,
            lb_win_valid     => sig_lb_win_valid
        );
        
        layer_c3: entity work.conv_control
        generic map(
            IMG_WIDTH  => 14,
            IMG_HEIGHT => 14,
            KERNEL     => 5,
            STRIDE     => 1,
            CHANNELS   => 6,
            FILTERS    => 16,
            ACTIVATION => "RELU",
            SHIFT      => (24, 24, 24, 23, 24, 24, 23, 24, 23, 23, 24, 23, 24, 24, 24, 24, others => 0),
            SCALE      => (21659, 21240, 14910, 15972, 17801, 22607, 11891, 17579, 12840, 14832, 21626, 12098, 22958, 16030, 19522, 18028, others => 0),
            PARALLEL_FILTERS => PARALLEL_FILTERS
        )
        port map(
            clk           => clk,
            rst           => rst,
            start         => start_layer(3),
            busy          => ctrl_bus(3).busy,
            done          => ctrl_bus(3).done,
            
            FILTER_BASE   => FILTER_BASE,
            IN_BASE       => IN_BASE,
            OUT_BASE      => OUT_BASE,
            
            w_rd_addr     => ctrl_bus(3).w_addr,
            w_rd_din      => w_din,
             
            x_rd_addr     => ctrl_bus(3).a_addr,
            x_rd_din      => a_din,
            
            y_wr_addr     => ctrl_bus(3).b_addr,
            y_wr_dout     => ctrl_bus(3).b_dout,
            y_wr_we       => ctrl_bus(3).b_we,
            
            ps_wr_addr    => ctrl_bus(3).ps_wr_addr,
            ps_wr_dout    => ctrl_bus(3).ps_wr_dout,
            ps_wr_we      => ctrl_bus(3).ps_wr_we,
        
            ps_rd_addr    => ctrl_bus(3).ps_rd_addr,
            ps_rd_din     => ps_rd_din,
            ps_rd_en      => ctrl_bus(3).ps_rd_en,
            
            dp_accumulate   => conv_datapath_mux(2).accumulate ,
            dp_psum         => conv_datapath_mux(2).psum,
            dp_filter       => conv_datapath_mux(2).weights,
            dp_result       => sig_result,
            
            rq_acc        => requant_mux(2).rq_acc,
            rq_bias       => requant_mux(2).rq_bias,
            rq_result     => sig_rq_result,
            rq_activation => requant_mux(2).rq_activation,
            rq_shift      => requant_mux(2).rq_shift,
            rq_scale      => requant_mux(2).rq_scale,
            
            lb_reset         => line_buffer_mux(3).rst,
            lb_cfg_kernel    => line_buffer_mux(3).cfg_kernel ,
            lb_cfg_stride    => line_buffer_mux(3).cfg_stride,
            lb_cfg_img_width => line_buffer_mux(3).cfg_img_width, 
            lb_pixel_out     => line_buffer_mux(3).pixel_in,
            lb_pixel_valid   => line_buffer_mux(3).pixel_valid,
            lb_win_valid     => sig_lb_win_valid
        );
        
        layer_s4: entity work.pool_layer
        generic map(
            IMG_WIDTH => 10,
            IMG_HEIGHT => 10,
            KERNEL => 2,
            STRIDE => 2,
            CHANNELS => 16
        )
        port map(
            clk           => clk,
            rst           => rst,
            start         => start_layer(4),
            busy          => ctrl_bus(4).busy,
            done          => ctrl_bus(4).done,
            
            IN_BASE       => IN_BASE,
            OUT_BASE      => OUT_BASE,
                  
            x_rd_addr     => ctrl_bus(4).b_addr,
            x_rd_din      => b_din,
            
            y_wr_addr     => ctrl_bus(4).a_addr,
            y_wr_dout     => ctrl_bus(4).a_dout,
            y_wr_we       => ctrl_bus(4).a_we,
            
            dp_result        => sig_pool_result,
            
            lb_reset         => line_buffer_mux(4).rst,
            lb_cfg_kernel    => line_buffer_mux(4).cfg_kernel ,
            lb_cfg_stride    => line_buffer_mux(4).cfg_stride,
            lb_cfg_img_width => line_buffer_mux(4).cfg_img_width, 
            lb_pixel_out     => line_buffer_mux(4).pixel_in,
            lb_pixel_valid   => line_buffer_mux(4).pixel_valid,
            lb_win_valid     => sig_lb_win_valid
        );
        
    layer_FC5: entity work.fc_control
        generic map(
            LANES         => LANES,
            N_INPUTS      => 400,
            N_NEURONS     => 120,
            ACTIVATION    => "RELU",
            SHIFT         => 23,
            SCALE         => 18475,
            EN_STRIDE     => TRUE,
            STRIDE_SIZE   => 25
    
        )
        port map(
            clk           => clk,
            rst           => rst,
            start         => start_layer(5),
            busy          => ctrl_bus(5).busy, 
            done          => ctrl_bus(5).done,
            
            W_BASE        => FILTER_BASE, 
            IN_BASE       => IN_BASE, 
            OUT_BASE      => OUT_BASE,
            
            w_rd_addr     => ctrl_bus(5).w_addr,
            w_rd_din      => w_din,
            
            x_rd_addr     => ctrl_bus(5).a_addr,
            x_rd_din      => a_din,
            
            y_wr_addr     => ctrl_bus(5).b_addr,
            y_wr_dout     => ctrl_bus(5).b_dout,
            y_wr_we       => ctrl_bus(5).b_we,
            
            dp_step_en   => mac_datapath_mux(1).step_en,
            dp_clear     => mac_datapath_mux(1).clear,
            dp_last      => mac_datapath_mux(1).last,
            dp_lane_en   => mac_datapath_mux(1).lane_en,
            dp_act       => mac_datapath_mux(1).x_in,
            dp_weight    => mac_datapath_mux(1).w_in, 
            dp_acc       => sig_mac_result,
            dp_acc_valid => sig_mac_result_valid,
            
            rq_acc        => requant_mux(3).rq_acc,
            rq_bias       => requant_mux(3).rq_bias,
            rq_result     => sig_rq_result,
            rq_activation => requant_mux(3).rq_activation,
            rq_shift      => requant_mux(3).rq_shift,
            rq_scale      => requant_mux(3).rq_scale
        );
        
    layer_FC6: entity work.fc_control
        generic map(
            LANES         => LANES,
            N_INPUTS      => 120,
            N_NEURONS     => 84,
            ACTIVATION    => "RELU",
            SHIFT         => 23,
            SCALE         => 17519
    
        )
        port map(
            clk           => clk,
            rst           => rst,
            start         => start_layer(6),
            busy          => ctrl_bus(6).busy, 
            done          => ctrl_bus(6).done,
            
            W_BASE        => FILTER_BASE, 
            IN_BASE       => IN_BASE, 
            OUT_BASE      => OUT_BASE,
            

            w_rd_addr     => ctrl_bus(6).w_addr,
            w_rd_din      => w_din,
            

            x_rd_addr     => ctrl_bus(6).b_addr,
            x_rd_din      => b_din,
            

            y_wr_addr     => ctrl_bus(6).a_addr,
            y_wr_dout     => ctrl_bus(6).a_dout,
            y_wr_we       => ctrl_bus(6).a_we,
            

            dp_step_en   => mac_datapath_mux(2).step_en,
            dp_clear     => mac_datapath_mux(2).clear,
            dp_last      => mac_datapath_mux(2).last,
            dp_lane_en   => mac_datapath_mux(2).lane_en,
            dp_act       => mac_datapath_mux(2).x_in,
            dp_weight    => mac_datapath_mux(2).w_in, 
            dp_acc       => sig_mac_result,
            dp_acc_valid => sig_mac_result_valid,
            
            rq_acc        => requant_mux(4).rq_acc,
            rq_bias       => requant_mux(4).rq_bias,
            rq_result     => sig_rq_result,
            rq_activation => requant_mux(4).rq_activation,
            rq_shift      => requant_mux(4).rq_shift,
            rq_scale      => requant_mux(4).rq_scale
        );
    
    layer_FC7: entity work.fc_control
        generic map(
            LANES         => 16,
            N_INPUTS      => 84,
            N_NEURONS     => 8,
            ACTIVATION    => "LINEAR",
            SHIFT         => 23,
            SCALE         => 12951
    
        )
        port map(
            clk           => clk,
            rst           => rst,
            start         => start_layer(7),
            busy          => ctrl_bus(7).busy, 
            done          => ctrl_bus(7).done,
            
            W_BASE        => FILTER_BASE, 
            IN_BASE       => IN_BASE, 
            OUT_BASE      => OUT_BASE,
            

            w_rd_addr     => ctrl_bus(7).w_addr,
            w_rd_din      => w_din,
            

            x_rd_addr     => ctrl_bus(7).a_addr,
            x_rd_din      => a_din,
            

            y_wr_addr     => ctrl_bus(7).b_addr,
            y_wr_dout     => ctrl_bus(7).b_dout,
            y_wr_we       => ctrl_bus(7).b_we,
            

            dp_step_en   => mac_datapath_mux(3).step_en,
            dp_clear     => mac_datapath_mux(3).clear,
            dp_last      => mac_datapath_mux(3).last,
            dp_lane_en   => mac_datapath_mux(3).lane_en,
            dp_act       => mac_datapath_mux(3).x_in,
            dp_weight    => mac_datapath_mux(3).w_in, 
            dp_acc       => sig_mac_result,
            dp_acc_valid => sig_mac_result_valid,
            
            rq_acc        => requant_mux(5).rq_acc,
            rq_bias       => requant_mux(5).rq_bias,
            rq_result     => sig_rq_result,
            rq_activation => requant_mux(5).rq_activation,
            rq_shift      => requant_mux(5).rq_shift,
            rq_scale      => requant_mux(5).rq_scale
        );
    
    line_buffer: entity work.line_buffer
        port map( 
            clk           => clk, 
            rst           => sig_lb_rst, 
            cfg_kernel    => sig_lb_cfg_kernel,
            cfg_stride    => sig_lb_cfg_stride,
            cfg_img_width => sig_lb_cfg_img_width,
            
            pixel_in    => sig_lb_pixel_in,
            pixel_valid => sig_lb_pixel_valid,
            
            win_valid  => sig_lb_win_valid,
            window_5x5 => sig_lb_window_5x5,
            window_2x2 => sig_lb_window_2x2
        );
              
    conv_datapath: entity work.conv_datapath
        generic map(
            PARALLEL_FILTERS => PARALLEL_FILTERS
        )
        port map(
            clk        => clk,
            accumulate => sig_accumulate,
            psum_in    => sig_psum,
            window_in  => sig_lb_window_5x5,
            weights_in => sig_weights,
            result_out => sig_result
        );  
    
    max_pooling: ENTITY WORK.pool_datapath_max
        generic map( 
            KERNEL => POOL_KERNEL 
        )
        port map( 
            clk       => clk,
            window_in => sig_lb_window_2x2, 
            max_out   => sig_pool_result 
        );
         
    mac_datapath: entity work.mac_datapath
        generic map(
            LANES        => LANES
        )
        port map(
            clk       => clk,
            rst       => rst,
            
            step_en   => sig_step_en,
            clear     => sig_clear,
            last      => sig_last,
            lane_en   => sig_lane_en,
            
            act_in    => sig_x_in,
            weight_in => sig_w_in,
             
            acc_out   => sig_mac_result,
            acc_valid => sig_mac_result_valid
        );
        
    requant_unit: entity work.requant_unit
        generic map(
            LANES => RQ_LANES
        )
        port map(
            clk        => clk,
            shift      => sig_rq_shift,
            scale      => sig_rq_scale,
            activation => sig_rq_activation,
            bias       => sig_rq_bias,
            acc        => sig_rq_acc,
            result     => sig_rq_result
        );
    
end Behavioral;