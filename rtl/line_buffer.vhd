LIBRARY ieee;
USE ieee.std_logic_1164.all;
USE ieee.numeric_std.all;
USE work.package_of_types.all;

ENTITY line_buffer IS
    GENERIC(
        MAX_IMG_WIDTH : INTEGER := 32; -- Tamanho Físico Máximo da Memória
        MAX_KERNEL    : INTEGER := 5   -- Tamanho Físico Máximo da Janela
    );
    PORT ( 
        clk, rst      : in std_logic;
        
        -- Sinais de Configuração Dinâmica
        cfg_kernel    : in integer range 2 to 5;
        cfg_stride    : in integer range 1 to 2;
        cfg_img_width : in integer range 1 to MAX_IMG_WIDTH;
        
        -- Entrada Serial
        pixel_in      : in std_logic_vector(DATA_WIDTH - 1 downto 0);
        pixel_valid   : in std_logic;
        
        -- Saídas
        win_valid     : out std_logic;
        window_5x5    : out slv_array(1 to MAX_KERNEL*MAX_KERNEL);
        window_2x2    : out slv_array(1 to 4)
    );
END line_buffer;

ARCHITECTURE Behavioral OF line_buffer IS

    -- Memórias Fisicamente fixas no tamanho MÁXIMO (5X5)
    type ram_t is array (0 to MAX_IMG_WIDTH-1) of std_logic_vector(DATA_WIDTH-1 downto 0);
    type line_buff_t is array (0 to MAX_KERNEL-2) of ram_t;
    signal line_rams : line_buff_t;
    
    signal wr_ptr    : integer range 0 to MAX_IMG_WIDTH-1 := 0;
    
    type window_matrix_t is array (0 to MAX_KERNEL-1, 0 to MAX_KERNEL-1) of std_logic_vector(DATA_WIDTH-1 downto 0);
    signal win_regs : window_matrix_t;

    -- Contadores de Posição
    signal col_idx : integer range 0 to MAX_IMG_WIDTH-1 := 0;
    signal row_idx : integer range 0 to MAX_IMG_WIDTH-1 := 0;
    
    signal cfg_kernel_r    :  integer range 2 to 5 := 5;
    signal cfg_stride_r    :  integer range 1 to 2 := 1;
    signal cfg_img_width_r :  integer range 1 to MAX_IMG_WIDTH := 32;
    signal pixel_in_r      : std_logic_vector(DATA_WIDTH - 1 downto 0) := (others => '0');
    signal pixel_valid_r   :  std_logic := '0';
        
    signal fill_cnt : integer := 0;

BEGIN

    PROCESS(clk)
        variable new_col : slv_array(0 to MAX_KERNEL-1);
        variable v_curr_col : integer;
        variable v_curr_row : integer;
        variable v_stride_ok : std_logic;
        variable v_warmup_cycles : integer;
    BEGIN
        if rising_edge(clk) then
            if rst = '1' then
                wr_ptr    <= 0;
                fill_cnt  <= 0;
                col_idx   <= 0;
                row_idx   <= 0;
                win_valid <= '0';
            else
                cfg_kernel_r <= cfg_kernel;
                cfg_stride_r <= cfg_stride;
                cfg_img_width_r <= cfg_img_width;
                pixel_in_r <= pixel_in;
                pixel_valid_r <= pixel_valid;
                
                if pixel_valid_r = '1' then
                    
                    v_curr_col := col_idx;
                    v_curr_row := row_idx;

                    -- 1. LÊ AS MEMÓRIAS (Pipeline)
                    for i in 0 to MAX_KERNEL-2 loop
                        new_col(i) := line_rams(i)(wr_ptr); 
                    end loop;
                    new_col(MAX_KERNEL-1) := pixel_in_r;

                    -- 2. GRAVA NAS MEMÓRIAS
                    line_rams(MAX_KERNEL-2)(wr_ptr) <= pixel_in_r;
                    for i in 0 to MAX_KERNEL-3 loop
                        line_rams(i)(wr_ptr) <= line_rams(i+1)(wr_ptr);
                    end loop;
                    
                    -- Zera quando chega no final da imagem atual
                    if wr_ptr = cfg_img_width_r - 1 then 
                        wr_ptr <= 0;
                    else 
                        wr_ptr <= wr_ptr + 1; 
                    end if;

                    -- 3. DESLOCA A JANELA
                    for r in 0 to MAX_KERNEL-1 loop
                        for c in 0 to MAX_KERNEL-2 loop
                            win_regs(r, c) <= win_regs(r, c+1);
                        end loop;
                        win_regs(r, MAX_KERNEL-1) <= new_col(r);
                    end loop;

                    -- 4. VALIDAÇÃO DINÂMICA
                    if cfg_kernel_r = 5 then
                        v_warmup_cycles := (cfg_img_width_r * 4) + 5;
                    else
                        v_warmup_cycles := cfg_img_width_r + 2;
                    end if;

                    if fill_cnt < v_warmup_cycles then
                        fill_cnt <= fill_cnt + 1;
                    end if;

                    if fill_cnt >= v_warmup_cycles - 1 then
                        
                        -- CHECAGEM DE BORDA
                        if (v_curr_col >= cfg_kernel_r-1) and (v_curr_row >= cfg_kernel_r-1) then
                            v_stride_ok := '0';
                            
                            if cfg_stride_r = 1 then
                                v_stride_ok := '1';
                            elsif cfg_stride_r = 2 then
                                if ((v_curr_col mod 2) /= 0) and ((v_curr_row mod 2) /= 0) then
                                    v_stride_ok := '1';
                                end if;
                            end if;
                            
                            win_valid <= v_stride_ok;
                        else
                            win_valid <= '0';
                        end if;
                    else
                        win_valid <= '0';
                    end if;

                    -- 5. ATUALIZAÇÃO DOS CONTADORES ESPACIAIS
                    if v_curr_col = cfg_img_width_r - 1 then
                        col_idx <= 0; 
                        if v_curr_row = cfg_img_width_r - 1 then 
                             row_idx <= 0; 
                        else
                             row_idx <= v_curr_row + 1;
                        end if;
                    else
                        col_idx <= v_curr_col + 1;
                    end if;

                else
                    win_valid <= '0';
                end if;
            end if;
        end if;
    END PROCESS;

    -- ROTEAMENTO DE SAÍDA
    GEN_FLAT_5x5: for r in 0 to MAX_KERNEL-1 generate
        GEN_FLAT_C_5x5: for c in 0 to MAX_KERNEL-1 generate
            window_5x5( (r*MAX_KERNEL) + c + 1 ) <= win_regs(r, c);
        end generate;
    end generate;

    window_2x2(1) <= win_regs(MAX_KERNEL-2, MAX_KERNEL-2);
    window_2x2(2) <= win_regs(MAX_KERNEL-2, MAX_KERNEL-1);
    window_2x2(3) <= win_regs(MAX_KERNEL-1, MAX_KERNEL-2);
    window_2x2(4) <= win_regs(MAX_KERNEL-1, MAX_KERNEL-1);

END Behavioral;