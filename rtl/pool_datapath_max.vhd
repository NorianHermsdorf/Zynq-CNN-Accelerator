library IEEE;
use IEEE.STD_LOGIC_1164.ALL;
use IEEE.NUMERIC_STD.ALL;
use WORK.package_of_types.all;

entity pool_datapath_max is
    Generic(
        KERNEL : INTEGER := 2
    );
    Port(
        clk       : in std_logic;
        window_in : in slv_array(1 to (KERNEL * KERNEL));
        max_out   : out std_logic_vector(DATA_WIDTH - 1 downto 0) 
    );
end pool_datapath_max;

architecture Behavioral of pool_datapath_max is
    constant n_elements : integer := (KERNEL * KERNEL);
    signal window_r     : signed_array(1 to n_elements);
    
    signal max_12_r : signed(DATA_WIDTH-1 downto 0) := (others => '0');
    signal max_34_r : signed(DATA_WIDTH-1 downto 0) := (others => '0');
begin
    process(clk)
    begin
        if rising_edge(clk) then

            -- ESTÁGIO 1: Registrador de Entrada
            for i in 1 to n_elements loop
                window_r(i) <= signed(window_in(i));
            end loop;
            
            -- ESTÁGIO 2: Primeira camada da árvore
            if window_r(1) > window_r(2) then
                max_12_r <= window_r(1);
            else
                max_12_r <= window_r(2);
            end if;
            
            if window_r(3) > window_r(4) then
                max_34_r <= window_r(3);
            else
                max_34_r <= window_r(4);
            end if;
         
            -- ESTÁGIO 3: Comparação Final
            if max_12_r > max_34_r then
                max_out <= std_logic_vector(max_12_r);
            else
                max_out <= std_logic_vector(max_34_r);
            end if;
            
        end if;
    end process;
end Behavioral;