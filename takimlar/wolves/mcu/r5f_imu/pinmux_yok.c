/*
 * KROKİ: pinmux bilerek boş. MCU_SPI0 padlerini (CLK, D0, D1, CS3 = MCU_MCAN0_TX) Linux açılışta kartın
 * aygıt ağacına göre kurar; firmware'in başka bir padi yanlışlıkla değiştirmemesi için burada hiçbir pad yazılmaz.
 * (SysConfig'in ürettiği generated/ti_pinmux_config.c derlenmez.)
 */
void Pinmux_init(void)
{
}
