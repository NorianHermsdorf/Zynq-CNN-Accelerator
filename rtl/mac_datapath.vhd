LIBRARY IEEE;
USE IEEE.STD_LOGIC_1164.ALL;
USE IEEE.NUMERIC_STD.ALL;
USE WORK.package_of_types.ALL;

ENTITY mac_datapath IS
    GENERIC(LANES: INTEGER := 32);
    PORT(
        clk, rst   : in  std_logic;
        clear      : in  std_logic;
        step_en    : in  std_logic;
        last       : in  std_logic;
        lane_en    : in  std_logic_vector(1 TO LANES);
        
        act_in     : in  std_logic_vector(DATA_WIDTH-1 DOWNTO 0);
        weight_in  : in  slv_array(1 TO LANES);

        acc_out    : out long_slv_array(1 TO LANES);
        acc_valid  : out std_logic
    );
END;

ARCHITECTURE Behavioral OF mac_datapath IS
    
    -- Sinais do Estágio 1 Registradores de Entrada
    SIGNAL clear_r      : std_logic := '0';
    SIGNAL step_en_r    : std_logic := '0';
    SIGNAL last_r       : std_logic := '0';
    SIGNAL lane_en_r    : std_logic_vector(1 TO LANES) := (OTHERS => '0');
    SIGNAL act_in_r     : SIGNED(DATA_WIDTH-1 DOWNTO 0) := (OTHERS => '0');
    SIGNAL weight_in_r  : signed_array(1 TO LANES) := (OTHERS => (OTHERS => '0'));

    -- Sinais do Estágio 2 (Acumulador e Saída)
    SIGNAL acc_r        : long_signed_array(1 TO LANES) := (OTHERS => (OTHERS => '0'));
    SIGNAL acc_valid_r  : std_logic := '0';
    
    ATTRIBUTE use_dsp : STRING;
    ATTRIBUTE use_dsp OF acc_r : SIGNAL IS "yes"; 

BEGIN
    
    PROCESS(clk)
    BEGIN
        IF rising_edge(clk) THEN
            IF rst = '1' THEN
                -- Reseta o Estágio 1
                clear_r     <= '0';
                step_en_r   <= '0';
                last_r      <= '0';
                lane_en_r   <= (OTHERS => '0');
                act_in_r    <= (OTHERS => '0');
                weight_in_r <= (OTHERS => (OTHERS => '0'));
                
                -- Reseta o Estágio 2
                acc_r       <= (OTHERS => (OTHERS => '0'));
                acc_valid_r <= '0';
            ELSE

                -- ESTÁGIO 1: REGISTRADORES DE ENTRADA
                clear_r     <= clear;
                step_en_r   <= step_en;
                last_r      <= last;
                lane_en_r   <= lane_en;
                act_in_r    <= signed(act_in);
                
                for i in 1 to lanes loop
                    weight_in_r(i) <= signed(weight_in(i));
                end loop;
                
                -- ESTÁGIO 2: MAC

                acc_valid_r <= '0'; 
                
                IF clear_r = '1' then
                    acc_r <= (OTHERS => (OTHERS => '0'));
                ELSIF step_en_r = '1' THEN
                    FOR i IN 1 TO LANES LOOP
                        IF lane_en_r(i) = '1' THEN
                            acc_r(i) <= acc_r(i) + resize(act_in_r * weight_in_r(i), ACC_WIDTH);
                        ELSE
                            acc_r(i) <= (OTHERS => '0');
                        END IF;
                    END LOOP;   
                END IF;
                
                IF last_r = '1' THEN 
                    acc_valid_r <= '1'; 
                END IF;
                
            END IF;
        END IF;
    END PROCESS;
    
    GEN: for i in 1 to LANES generate
        acc_out(i) <= std_logic_vector(acc_r(i));
    end generate;
    
    acc_valid <= acc_valid_r;
    
END Behavioral;