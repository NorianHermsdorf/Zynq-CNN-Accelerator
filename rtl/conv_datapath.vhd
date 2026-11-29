library IEEE;
use IEEE.STD_LOGIC_1164.ALL;
use IEEE.NUMERIC_STD.ALL;
use WORK.package_of_types.all;

entity conv_datapath is
    Generic(
        PARALLEL_FILTERS : INTEGER := 1;
        KERNEL           : INTEGER := 5
    );
    Port ( 
        clk        : in  std_logic;
        accumulate : in  std_logic;
        
        window_in  : in  slv_array(1 to (KERNEL * KERNEL));
        weights_in : in  slv_matrix_array(1 TO PARALLEL_FILTERS);
        psum_in    : in  long_slv_array(1 TO PARALLEL_FILTERS);
        
        result_out : out long_slv_array(1 TO PARALLEL_FILTERS) 
    );
end conv_datapath;

architecture Behavioral of conv_datapath is

    CONSTANT KERNEL_SIZE     : INTEGER := KERNEL * KERNEL;
    CONSTANT MAX_KERNEL_SIZE : INTEGER := 25; 
    
    signal window_in_r  : signed_array(1 to (KERNEL * KERNEL));
    signal weights_in_r : array_signed_array(1 TO PARALLEL_FILTERS);
    signal psum_in_r    : long_signed_array(1 TO PARALLEL_FILTERS);
    signal accumulate_r : std_logic := '0';
    
    type prod_array_t is array(1 to MAX_KERNEL_SIZE) of signed(ACC_WIDTH-1 downto 0);
    type array_prod_array_t is array(1 TO PARALLEL_FILTERS) of prod_array_t;
    
    -- Sinais dos estágios
    signal prods : array_prod_array_t := (others => (others => (others => '0')));
    type stage_sum_t is array(1 TO PARALLEL_FILTERS) of prod_array_t;
    
    signal s1 : stage_sum_t := (others => (others => (others => '0'))); 
    signal s2 : stage_sum_t := (others => (others => (others => '0')));
    signal s3 : stage_sum_t := (others => (others => (others => '0'))); 
    signal s4 : stage_sum_t := (others => (others => (others => '0'))); 
    
    attribute use_dsp : string;
    attribute use_dsp of prods : signal is "yes"; 

    signal sum_reg : long_signed_array(1 to PARALLEL_FILTERS);

begin

    process(clk)
    begin
        if rising_edge(clk) then
            accumulate_r <= accumulate;
            
            for i in 1 to KERNEL_SIZE loop
                window_in_r(i) <= signed(window_in(i));
            end loop;
        end if;
    end process;
    
    GEN: for p in 1 to PARALLEL_FILTERS generate
        process(clk)
        begin
            if rising_edge(clk) then
            
                psum_in_r(p) <= signed(psum_in(p));
                
                for i in 1 to KERNEL_SIZE loop
                    weights_in_r(p)(i) <= signed(weights_in(p)(i));
                end loop;
                accumulate_r <= accumulate;
                
                -- ESTAGIO 1: Multiplicacao (25 valores)
                for i in 1 to MAX_KERNEL_SIZE loop
                    if i <= KERNEL_SIZE then
                        prods(p)(i) <= resize(window_in_r(i) * weights_in_r(p)(i), ACC_WIDTH);
                    else
                        prods(p)(i) <= (others => '0');
                    end if;
                end loop;
                
                -- ESTAGIO 2: Primeiro estágio da árvore de soma (25 -> 13 valores)
                for i in 1 to 12 loop
                    s1(p)(i) <= prods(p)(2*i-1) + prods(p)(2*i);
                end loop;
                s1(p)(13) <= prods(p)(MAX_KERNEL_SIZE);
                
                -- ESTAGIO 3: Segunda estágio da árvore de soma (13 -> 7 valores)
                for i in 1 to 6 loop
                    s2(p)(i) <= s1(p)(2*i-1) + s1(p)(2*i);
                end loop;
                s2(p)(7) <= s1(p)(13);
                
                -- ESTAGIO 4: Terceira estágio da árvore de soma (7 -> 4 valores)
                for i in 1 to 3 loop
                    s3(p)(i) <= s2(p)(2*i-1) + s2(p)(2*i);
                end loop;
                s3(p)(4) <= s2(p)(7);


                -- ESTAGIO 5: Quarta estágio da árvore de soma (4 -> 2 valores)
                s4(p)(1) <= s3(p)(1) + s3(p)(2);
                s4(p)(2) <= s3(p)(3) + s3(p)(4);
                

                -- ESTAGIO 6: Acumulador Final + PSum
                if accumulate_r = '1' then
                    sum_reg(p) <= s4(p)(1) + s4(p)(2) + psum_in_r(p);
                else
                    sum_reg(p) <= s4(p)(1) + s4(p)(2);
                end if;
                
            end if;
        end process;
    end generate GEN;
    
    GEN1: for i in 1 to PARALLEL_FILTERS generate
        result_out(i) <= std_logic_vector(sum_reg(i));
    end generate;

end Behavioral;