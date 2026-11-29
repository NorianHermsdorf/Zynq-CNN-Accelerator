LIBRARY IEEE;
USE IEEE.STD_LOGIC_1164.ALL;
USE IEEE.NUMERIC_STD.ALL;

PACKAGE package_of_types IS
    CONSTANT DATA_WIDTH      : INTEGER := 8;
    CONSTANT ACC_WIDTH       : INTEGER := 4 * DATA_WIDTH ;
    CONSTANT BRAM_LATENCY    : INTEGER := 2;
    CONSTANT RQ_LATENCY      : INTEGER := 6;
    CONSTANT BRAM_WIDTH      : INTEGER := 128;
    CONSTANT WE_WIDTH        : INTEGER := 16;
    CONSTANT KERNEL          : INTEGER := 5;
    CONSTANT PARALLEL_FILTERS: INTEGER := 1;
    CONSTANT RQ_LANES        : NATURAL := 2;
    CONSTANT BRAM_PSUM_WIDTH : INTEGER := ACC_WIDTH * PARALLEL_FILTERS;
    CONSTANT ADDR_PSUM_WIDTH : INTEGER := 11;
    CONSTANT PSUM_WE_WIDTH   : INTEGER := 4;
    CONSTANT ADDR_AB_WIDTH   : INTEGER := 9;
    CONSTANT ADDR_W_WIDTH    : INTEGER := 13;
    CONSTANT MAX_FILTERS     : INTEGER := 16;
    
    type shift_array is array(NATURAL RANGE <>) of NATURAL range 0 to ACC_WIDTH - 1;
    type integer_array is array(NATURAL RANGE <>) of integer;
    type scale_array is array(NATURAL RANGE <>) of std_logic_vector(2*DATA_WIDTH - 1 downto 0);

    type slv_array is array (natural range <>) of std_logic_vector(DATA_WIDTH - 1 downto 0);
    type long_slv_array is array (natural range <>) of std_logic_vector(ACC_WIDTH - 1 downto 0);
    type slv_matrix_array is array(natural range <>) of slv_array(1 to KERNEL*KERNEL);
     
    SUBTYPE data_signed is SIGNED(DATA_WIDTH-1 DOWNTO 0);
    TYPE signed_array is ARRAY (NATURAL RANGE <>) OF data_signed;
    TYPE array_signed_array is ARRAY (NATURAL RANGE <>) OF signed_array(1 to KERNEL*KERNEL);
    TYPE long_signed_array is ARRAY (NATURAL RANGE <>) OF SIGNED(ACC_WIDTH - 1 downto 0);
    
    function ceil_div(a, b : integer) return integer;
    function slv_to_signed(s: std_logic_vector(DATA_WIDTH-1 downto 0)) return signed;
    function signed_to_slv(s: signed(DATA_WIDTH-1 downto 0)) return std_logic_vector;
    function get_byte(word128 : std_logic_vector; b : integer) return std_logic_vector;
    
END package_of_types;

PACKAGE BODY package_of_types IS
    
    function slv_to_signed(s: std_logic_vector(DATA_WIDTH-1 downto 0)) return signed is
    begin return signed(s); end;
    
    function signed_to_slv(s: signed(DATA_WIDTH-1 downto 0)) return std_logic_vector is
    begin return std_logic_vector(s); end;
    
    function ceil_div(a, b : integer) return integer is
    begin return (a + b - 1) / b; end;

    function get_byte(word128 : std_logic_vector; b : integer) return std_logic_vector is
        variable lo : integer;
    begin
        lo := 8 * b;
        return word128(lo + 7 downto lo);
    end;
    
END package_of_types;