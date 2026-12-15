library ieee;
use ieee.std_logic_1164.all;

-- Plain bit forwarding from the operating flexray_interceptor, override=false.
-- No frame parsing, CRC rewriting, command receiver or log storage.
entity flexray_repeater is
  port (
    clk, rst : in std_ulogic;
    rx_0, rx_1 : in std_ulogic;
    tx_0, tx_1, tx_en_0, tx_en_1 : out std_ulogic
  );
end entity;

architecture rtl of flexray_repeater is
  signal s_tx_0, s_tx_1 : std_ulogic := '1';
  signal tx_0_delayed, tx_1_delayed : std_ulogic_vector(7 downto 0) := (others => '1');
begin
  tx_0 <= s_tx_0;
  tx_1 <= s_tx_1;

  forward_bits : process(clk, rst)
  begin
    if rst = '1' then
      s_tx_0 <= '1';
      s_tx_1 <= '1';
      tx_0_delayed <= (others => '1');
      tx_1_delayed <= (others => '1');
    elsif rising_edge(clk) then
      tx_0_delayed <= tx_0_delayed(6 downto 0) & s_tx_0;
      tx_1_delayed <= tx_1_delayed(6 downto 0) & s_tx_1;
      if rx_1 = '0' and tx_1_delayed = b"11111111" then
        s_tx_0 <= '0';
      else
        s_tx_0 <= '1';
      end if;
      if rx_0 = '0' and tx_0_delayed = b"11111111" then
        s_tx_1 <= '0';
      else
        s_tx_1 <= '1';
      end if;
    end if;
  end process;

  manage_enables : process(clk, rst)
    variable bus_0_idle_counter : integer range 0 to 80 := 80;
    variable bus_1_idle_counter : integer range 0 to 80 := 80;
  begin
    if rst = '1' then
      tx_en_0 <= '1';
      tx_en_1 <= '1';
      bus_0_idle_counter := 80;
      bus_1_idle_counter := 80;
    elsif rising_edge(clk) then
      if s_tx_0 = '0' then
        bus_0_idle_counter := 0;
        tx_en_0 <= '0';
      elsif bus_0_idle_counter < 80 then
        bus_0_idle_counter := bus_0_idle_counter + 1;
        tx_en_0 <= '0';
      else
        tx_en_0 <= '1';
      end if;
      if s_tx_1 = '0' then
        bus_1_idle_counter := 0;
        tx_en_1 <= '0';
      elsif bus_1_idle_counter < 80 then
        bus_1_idle_counter := bus_1_idle_counter + 1;
        tx_en_1 <= '0';
      else
        tx_en_1 <= '1';
      end if;
    end if;
  end process;
end architecture;
