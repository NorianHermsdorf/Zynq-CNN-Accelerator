LIBRARY ieee;
USE ieee.std_logic_1164.all;
USE ieee.numeric_std.all;
USE work.package_of_types.all;

ENTITY fc_control IS
    GENERIC(
        LANES        : NATURAL   := 16;
        N_INPUTS     : NATURAL   := 32;
        N_NEURONS    : NATURAL   := 16;
        ACTIVATION   : STRING    := "RELU";
        SHIFT        : NATURAL   := 0;
        SCALE        : INTEGER   := 1;
        EN_STRIDE    : BOOLEAN   := FALSE;
        STRIDE_SIZE  : NATURAL   := 25
        
    );
    PORT(
        clk, rst : in  std_logic;
        start    : in  std_logic;
        busy, done : out std_logic;
        
        -- Endereços Base
        W_BASE : in unsigned(ADDR_W_WIDTH-1 downto 0);
        IN_BASE : in unsigned(ADDR_AB_WIDTH-1 downto 0);
        OUT_BASE : in unsigned(ADDR_AB_WIDTH-1 downto 0);
        
        -- Porta (Pesos + Bias)
        w_rd_addr    : out std_logic_vector(ADDR_W_WIDTH-1 downto 0);
        w_rd_din   : in  std_logic_vector(BRAM_WIDTH-1 downto 0);
        
        -- Porta BRAM A (Entradas X)
        x_rd_addr : out std_logic_vector(ADDR_AB_WIDTH-1 downto 0);
        x_rd_din : in  std_logic_vector(BRAM_WIDTH-1 downto 0);
        
        -- Porta BRAM B Escrita (Saída)
        y_wr_addr : out std_logic_vector(ADDR_AB_WIDTH-1 downto 0);
        y_wr_dout  : out std_logic_vector(BRAM_WIDTH-1 downto 0);
        y_wr_we   : out std_logic_vector(WE_WIDTH-1 downto 0);
        
        -- Datapath
        dp_step_en   : out std_logic;
        dp_clear     : out std_logic;
        dp_last      : out std_logic;
        dp_lane_en   : out std_logic_vector(1 to LANES);
        dp_act       : out std_logic_vector(DATA_WIDTH-1 downto 0);
        dp_weight    : out slv_array(1 to LANES);
        dp_acc       : in long_slv_array(1 to LANES);
        dp_acc_valid : in std_logic;
        
        -- Requantização
        rq_acc        : out long_slv_array(1 to RQ_LANES);
        rq_bias       : out long_slv_array(1 to RQ_LANES);
        rq_result     : in slv_array(1 to RQ_LANES);
        rq_activation : out std_logic;
        rq_shift      : out shift_array(1 to RQ_LANES);
        rq_scale      : out scale_array(1 to RQ_LANES)     
    );
END fc_control;

ARCHITECTURE Behavioral OF fc_control IS
    
    constant BYTES_PER_WORD   : integer := ceil_div(BRAM_WIDTH, DATA_WIDTH); -- 16 bytes
    constant BIAS_PER_WORD    : integer := ceil_div(BRAM_WIDTH, ACC_WIDTH);
    constant GROUPS           : integer := ceil_div(N_NEURONS, LANES);
    constant MAX_BIAS_WORDS   : integer := ceil_div(LANES, BIAS_PER_WORD);
    constant WORDS_TOTAL_W    : integer := (GROUPS * (N_INPUTS + MAX_BIAS_WORDS));
    
    function calc_words_x return integer is
    begin
        if EN_STRIDE then
            return (N_INPUTS / STRIDE_SIZE) * ceil_div(STRIDE_SIZE, BYTES_PER_WORD);
        else
            return ceil_div(N_INPUTS, BYTES_PER_WORD);
        end if;
    end function;
    
    constant WORDS_TOTAL_X : integer := calc_words_x;
    
    
    type states is (IDLE, SETUP, LOAD_BIAS, MAC, WAIT_MAC_RESULT, REQUANT, WRITE_RESULT, NEXT_GROUP, DONE_LAYER);
    signal state : states := IDLE;
    
    -- Índices
    signal neuron_group_cnt : integer range 0 to GROUPS-1 := 0;
    signal byte_ptr         : integer range 0 to BYTES_PER_WORD := 0;
    signal w_req_idx        : integer range 0 to N_INPUTS := 0; ---contador de requisições
    signal inputs_processed : integer range 0 to N_INPUTS := 0; ---(0..N_IN-1)
    signal channel_byte_cnt : integer range 0 to STRIDE_SIZE := 0;
    signal rq_cnt           : integer range 0 to LANES + 1;
    signal rq_read_cnt      : integer range 0 to LANES + 1 := 0;
    signal x_addr_idx       : integer range 0 to WORDS_TOTAL_X + 1:= 0;
    signal w_addr_idx       : integer range 0 to WORDS_TOTAL_W + 1 := 0;
    signal bias_words_cnt   : integer range 0 to MAX_BIAS_WORDS := 0;
    signal bias_words_readed : integer range 0 to MAX_BIAS_WORDS := 0;
    signal bias_words       : integer range 1 to MAX_BIAS_WORDS;
    signal bias_r           : long_slv_array(1 to LANES);
    
    -- Buffers
    signal input_buffer      : std_logic_vector(BRAM_WIDTH-1 downto 0); -- Buffer em uso
    signal input_next_buffer : std_logic_vector(BRAM_WIDTH-1 downto 0); -- Buffer de prefetch
    signal acc_r             : long_slv_array(1 to LANES);
    signal out_r             : std_logic_vector(BRAM_WIDTH-1 downto 0);
    
    -- Controle de Latência
    signal lat_cnt    : integer range 0 to BRAM_LATENCY+1 := 0;
    signal rq_lat_cnt : integer range 0 to RQ_LATENCY + 1 := 0;
    
    signal lane_en_r  : std_logic_vector(1 to LANES) := (others => '0');
    
     
BEGIN
    
    busy <= '1' when state /= IDLE else '0';
    rq_activation <= '1' when ACTIVATION = "RELU" else '0';
    
    GEN_RQ_IN: for p in 1 to RQ_LANES generate
        rq_scale(p) <= std_logic_vector(to_unsigned(SCALE, 2*DATA_WIDTH));
        rq_shift(p) <= SHIFT;
    end generate;
    
    PROCESS(clk)
        variable base_neuron     : integer;
        variable n_left          : integer;
        variable current_byte    : std_logic_vector(DATA_WIDTH - 1 downto 0);
        variable global_byte_idx : integer;
        variable bias_addr_off   : integer;
        variable rq_acc_r        : long_slv_array(1 to RQ_LANES);
        variable rq_bias_r       : long_slv_array(1 to RQ_LANES);
        variable active_lanes    : integer;
               
    begin
        if rising_edge(clk) then
            if rst='1' then
                state <= IDLE;
                dp_step_en <= '0';
                y_wr_we <= (others => '0');
            else
                dp_step_en <= '0';
                dp_last <= '0';
                dp_clear <= '0';
                y_wr_we <= (others => '0');
                
                case state is
                    when IDLE =>
                        done <= '0';
                        if start = '1' then
                            neuron_group_cnt <= 0;
                            w_addr_idx <= 0;  
                            x_addr_idx <= 0;   

                            state <= SETUP;
                        end if;

                    -- 1. DISPARO SIMULTÂNEO (Bias na A + Primeiro X na B)
                    when SETUP =>
                        -- Configura Lanes
                        base_neuron := neuron_group_cnt * LANES;
                        n_left := N_NEURONS - base_neuron;
                        for i in 1 to LANES loop
                            if i <= n_left then lane_en_r(i) <= '1'; else lane_en_r(i) <= '0'; end if;
                        end loop;
                        
                        if n_left > LANES then
                            active_lanes := LANES;
                        else
                            active_lanes := n_left;
                        end if;
                        
                        bias_words <= ceil_div(active_lanes, BIAS_PER_WORD);
                                       
                        -- Dispara a primeira Leitura dos Bias
                        w_rd_addr <= std_logic_vector(W_BASE + to_unsigned(w_addr_idx, ADDR_W_WIDTH));
                        w_addr_idx <= w_addr_idx + 1;
                        bias_words_cnt <= 1; 
                        bias_words_readed <= 0;
                        
                        --- dispara a leitura das primeiras entradas
                        x_rd_addr <= std_logic_vector(IN_BASE); -- Endereço 0 da entrada
                        x_addr_idx <= x_addr_idx + 1;
                                                                                           
                        lat_cnt <= 0;
                        state <= LOAD_BIAS;
                        
                    when LOAD_BIAS =>
                        if(bias_words_cnt < bias_words) then
                            w_rd_addr <= std_logic_vector(W_BASE + to_unsigned(w_addr_idx, ADDR_W_WIDTH));
                            w_addr_idx <= w_addr_idx + 1;
                            bias_words_cnt <= bias_words_cnt + 1;
                                                     
                        end if;
                        
                        if lat_cnt < BRAM_LATENCY then
                            lat_cnt <= lat_cnt + 1;
                        else
                            if(bias_words_readed < bias_words) then
                                if(bias_words_readed = 0) then
                                    input_buffer <= x_rd_din; --- Guarda a entrada no buffer
                                end if;
                                
                                for i in 1 to BIAS_PER_WORD loop
                                    if(i + (BIAS_PER_WORD*bias_words_readed)) <= LANES then
                                        bias_r(i + (BIAS_PER_WORD*bias_words_readed)) <= w_rd_din(ACC_WIDTH*i-1 downto ACC_WIDTH*(i-1));
                                    end if;
                                end loop;
                                
                                bias_words_readed <= bias_words_readed + 1;
                            else

                                byte_ptr <= 0;
                                
                                --- Dispara a leitura de pesos
                                w_rd_addr <= std_logic_vector(W_BASE + to_unsigned(w_addr_idx, ADDR_W_WIDTH));
                                w_addr_idx <= w_addr_idx + 1;
                                
                                w_req_idx <= 1;
                                
                                channel_byte_cnt <= 0;
                                inputs_processed <= 0;
                                lat_cnt <= 0;
                                
                                dp_clear <= '1';
                                state <= MAC;
                                
                            end if;
                        end if;
                        
                    when MAC =>
                        
                        -- PEDIDO DE PESOS
                        if (inputs_processed < N_INPUTS) then
                             -- Dispara leitura do próximo peso
                             if(w_req_idx < N_INPUTS) then
                                w_rd_addr <= std_logic_vector(W_BASE + to_unsigned(w_addr_idx, ADDR_W_WIDTH));
                                w_addr_idx <= w_addr_idx + 1;
                                
                                w_req_idx <= w_req_idx + 1;
                             end if;
                        end if;

                        -- VERIFICAÇÃO DE LATÊNCIA (Apenas para o PRIMEIRO dado)
                        if lat_cnt < BRAM_LATENCY then
                            lat_cnt <= lat_cnt + 1;
                            dp_step_en <= '0'; 
                        else
                            -- Processa dados a cada clock.
                            if(inputs_processed < N_INPUTS) then
                                
                                -- 1. Processamento do Dado Atual
                                current_byte := get_byte(input_buffer, byte_ptr);
                                dp_act <= current_byte;
                                dp_lane_en <= lane_en_r;
                                dp_step_en <= '1';
                                dp_clear <= '0';
                                
                                -- Aplica pesos
                                for i in 1 to LANES loop
                                    dp_weight(i) <= w_rd_din(8*i-1 downto 8*(i-1));
                                end loop;
                                
                                -- 2. Dispara a próxima leitura de ativações
                                if(byte_ptr = 0) then 
                                    if (x_addr_idx < WORDS_TOTAL_X) then 
                                        x_rd_addr <= std_logic_vector(IN_BASE + to_unsigned(x_addr_idx, ADDR_AB_WIDTH));
                                        x_addr_idx <= x_addr_idx + 1;
                                    end if;
                                end if;
                                
                                -- Captura Buffer X
                                if(byte_ptr = BRAM_LATENCY + 1) then
                                    input_next_buffer <= x_rd_din;
                                end if;
                                
                                if (EN_STRIDE and channel_byte_cnt = STRIDE_SIZE - 1) then
                                    byte_ptr <= 0; 
                                    input_buffer <= input_next_buffer; 
                                    channel_byte_cnt <= 0;
                                    
                                elsif (byte_ptr = BYTES_PER_WORD - 1) then
                                    byte_ptr <= 0; 
                                    input_buffer <= input_next_buffer; 
                                    if EN_STRIDE then channel_byte_cnt <= channel_byte_cnt + 1; end if;
                                    
                                else
                                    byte_ptr <= byte_ptr + 1;
                                    if EN_STRIDE then channel_byte_cnt <= channel_byte_cnt + 1; end if;
                                end if;
                                
                                
                                
                                if (inputs_processed = N_INPUTS - 1) then
                                    dp_last <= '1';
                                    state <= WAIT_MAC_RESULT;
                                end if;
                                
                                inputs_processed <= inputs_processed + 1; 
                            end if;
                        end if;
                        
                    -- 3. FINALIZAÇÃO E ESCRITA
                    when WAIT_MAC_RESULT =>
                        dp_step_en  <= '0';  
                                            
                        if dp_acc_valid = '1' then 
                            acc_r <= dp_acc;
                            rq_lat_cnt  <= 0;
                            rq_cnt      <= 0;
                            rq_read_cnt <= 0;
                            out_r     <= (OTHERS => '0');
                            state <= REQUANT; 
                        end if;
                    when REQUANT =>
                        if(rq_cnt < LANES) then
                            for i in 1 to RQ_LANES loop
                                if lane_en_r(i + rq_cnt) = '1' then
                                    rq_acc_r(i) := acc_r(i + rq_cnt);
                                    rq_bias_r(i) := bias_r(i + rq_cnt);
                                else
                                    rq_acc_r(i) :=  (OTHERS => '0'); 
                                    rq_bias_r(i) :=  (OTHERS => '0');    
                                end if;
                            end loop;
                            
                            rq_acc <= rq_acc_r;
                            rq_bias <= rq_bias_r;
                            
                            rq_cnt <= rq_cnt + RQ_LANES;
                        end if;
                        
                        if(rq_lat_cnt <= RQ_LATENCY) then
                            rq_lat_cnt <= rq_lat_cnt + 1;
                        else
                            if(rq_read_cnt < LANES) then
                                for i in 1 to RQ_LANES loop
                                    out_r(DATA_WIDTH*(i + rq_read_cnt) - 1 downto DATA_WIDTH*(i + rq_read_cnt - 1)) <= std_logic_vector(rq_result(i));
                                end loop;
                                rq_read_cnt <= rq_read_cnt + RQ_LANES;
                            else
                                state <= WRITE_RESULT;
                            end if;
                        end if;
                        
                    when WRITE_RESULT =>

                        y_wr_addr <= std_logic_vector(OUT_BASE + to_unsigned(neuron_group_cnt, ADDR_AB_WIDTH));
                        y_wr_dout  <= out_r;
                        y_wr_we   <= (others => '1');
                        state <= NEXT_GROUP;

                    when NEXT_GROUP =>
                        if neuron_group_cnt = GROUPS - 1 then
                            state <= DONE_LAYER;
                        else
                            neuron_group_cnt <= neuron_group_cnt + 1;
                            x_addr_idx <= 0;
                            state <= SETUP; -- Volta a carregar Bias e X[0] em paralelo
                        end if;

                    when DONE_LAYER =>
                        done <= '1';
                        if start='0' then state <= IDLE; end if;
                end case;
            end if;
        end if;
    end process;
END Behavioral;