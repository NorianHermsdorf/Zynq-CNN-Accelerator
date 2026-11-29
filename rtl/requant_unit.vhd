LIBRARY IEEE;
USE IEEE.STD_LOGIC_1164.ALL;
USE IEEE.NUMERIC_STD.ALL;
USE WORK.package_of_types.ALL;

ENTITY requant_unit IS
    GENERIC(LANES: NATURAL := RQ_LANES);
    PORT(
        clk        : in std_logic;
        shift      : in shift_array(1 to LANES);
        scale      : in scale_array(1 to LANES);
        activation : in std_logic;
        bias       : in long_slv_array(1 to LANES);
        acc        : in long_slv_array(1 to LANES);
        result     : out slv_array(1 to LANES)
    );
END;

ARCHITECTURE Behavioral OF requant_unit IS

    type mult_array is array(NATURAL RANGE <>) of signed((ACC_WIDTH + 2*DATA_WIDTH) - 1 downto 0);
    type scale_signed_array is array(NATURAL RANGE <>) of signed(2*DATA_WIDTH - 1 downto 0);
    -- Registradores de Pipeline
    signal sum_r     : long_signed_array(1 to LANES);
    signal mult_r    : mult_array(1 to LANES) := (others => (others => '0'));
    signal round_r   : mult_array(1 to LANES) := (others => (others => '0'));
    
    signal shifted_r : mult_array(1 to LANES) := (others => (others => '0')); 
    
    signal out_r     : signed_array(1 to LANES) := (others => (others => '0'));
    signal acc_r     : long_signed_array(1 to LANES) := (others => (others => '0'));
    signal bias_r    : long_signed_array(1 to LANES) := (others => (others => '0'));
    signal scale_r   : scale_signed_array(1 to LANES) := (others => (others => '0'));
    signal shift_r, shift_r1, shift_r2, shift_r3   : shift_array(1 to LANES) := (others => 0);
    signal act_r, act_r1, act_r2, act_r3, act_r4 : std_logic := '0';
    
    signal offset_r1 : mult_array(1 to LANES) := (others => (others => '0'));
    signal offset_r2 : mult_array(1 to LANES) := (others => (others => '0'));
    
    FUNCTION clip_func(input: SIGNED; act_type: STD_LOGIC) RETURN SIGNED IS
        CONSTANT max_val : INTEGER := (2**(DATA_WIDTH-1)) - 1;
        CONSTANT min_val : INTEGER := -(2**(DATA_WIDTH-1));
    BEGIN
        IF act_type = '1' THEN -- RELU
            IF input < 0 THEN 
                return to_signed(0, DATA_WIDTH);
            ELSIF input > to_signed(max_val, input'length) THEN 
                return to_signed(max_val, DATA_WIDTH);
            ELSE 
                return resize(input, DATA_WIDTH); 
            END IF;
        ELSE -- LINEAR / SATURAÇÃO
            IF input > to_signed(max_val, input'length) THEN 
                return to_signed(max_val, DATA_WIDTH);  
            ELSIF input < to_signed(min_val, input'length) THEN 
                return to_signed(min_val, DATA_WIDTH);  
            ELSE 
                return resize(input, DATA_WIDTH);   
            END IF;
        END IF;
    END clip_func;
    
    ATTRIBUTE use_dsp : STRING;
    ATTRIBUTE use_dsp OF mult_r : SIGNAL IS "yes"; 

begin
    
    process(clk)
    begin
        if rising_edge(clk) then
            -- ESTÁGIO 0: Registradores de Entrada
            for i in 1 to lanes loop
                acc_r(i)   <= signed(acc(i));
                bias_r(i)  <= signed(bias(i));
                scale_r(i) <= signed(scale(i));
            end loop;

            shift_r <= shift;
            shift_r1 <= shift_r;
            shift_r2 <= shift_r1;
            shift_r3 <= shift_r2;
            
            act_r  <= activation;
            act_r1 <= act_r;
            act_r2 <= act_r1;
            act_r3 <= act_r2;
            act_r4 <= act_r3;
            
            for i in 1 to LANES loop
                -- ESTÁGIO 1: Pré-Soma
                sum_r(i)  <= bias_r(i) + acc_r(i);
                             
                IF shift_r(i) > 0 THEN
                    offset_r1(i) <= to_signed(2**(shift_r(i)-1), offset_r1(i)'length);
                ELSE
                    offset_r1(i) <= (others => '0');
                END IF;
                
                -- ESTÁGIO 2: Multiplicação
                mult_r(i) <= sum_r(i) * scale_r(i);
                offset_r2(i) <= offset_r1(i);
                
                -- ESTÁGIO 3: Arredondamento Simétrico
                
                IF offset_r2(i) > 0 THEN
                    IF mult_r(i) < 0 THEN
                        round_r(i) <= mult_r(i) + offset_r2(i) - 1;
                    ELSE
                        round_r(i) <= mult_r(i) + offset_r2(i);
                    END IF;
                ELSE
                    round_r(i) <= mult_r(i);
                END IF;

                -- ESTÁGIO 4: Deslocamento
                shifted_r(i) <= shift_right(round_r(i), shift_r3(i));
                
                -- ESTÁGIO 5: Saturação/ReLU) e Saída
                out_r(i) <= clip_func(shifted_r(i), act_r4);
                
            end loop;
        end if;
    end process;
    
    GEN: for i in 1 to LANES generate
        result(i) <= std_logic_vector(out_r(i)); 
    end generate;
    
END Behavioral;