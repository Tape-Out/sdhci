<div align="center">

<h1>sdhci</h1>

<a href="https://github.com/Tape-Out/xrspec"><img alt="spec" src="https://img.shields.io/badge/spec-v0.3-2E3440?style=flat-square"></a>
<img alt="lang" src="https://img.shields.io/badge/lang-BSV+BH-4C6A92?style=flat-square">
<img alt="bus" src="https://img.shields.io/badge/bus-flat-5E81AC?style=flat-square">
<a href="LICENSE-MIT"><img alt="MIT" src="https://img.shields.io/badge/MIT-5E81AC?style=flat-square"></a>
<a href="LICENSE-APACHE"><img alt="Apache-2.0" src="https://img.shields.io/badge/Apache--2.0-6D8CB5?style=flat-square"></a>
<a href="LICENSE-MULAN"><img alt="MulanPSL-2.0" src="https://img.shields.io/badge/MulanPSL--2.0-8FC6D6?style=flat-square"></a>

<sub>SD host controller with the register layout of the Linux sdhci driver, a one-bit bus and single-block PIO transfers.</sub>

</div>

<hr>

<h3>Configuration</h3>

<div align="center">
<table>
<tr><th align="center" valign="middle"><small>Knob</small></th><th align="center" valign="middle"><small>Default</small></th><th align="center" valign="middle"><small>Type / Domain</small></th><th align="center" valign="middle"><small>Description</small></th></tr>
<tr><td align="center" valign="middle"><small><code>bus4</code></small></td><td align="center" valign="middle"><small><code>False</code></small></td><td align="center" valign="middle"><small><code>bool</code></small></td><td align="center" valign="middle"><small>Feature toggle bus4</small></td></tr>
<tr><td align="center" valign="middle"><small><code>irqInject</code></small></td><td align="center" valign="middle"><small><code>False</code></small></td><td align="center" valign="middle"><small><code>bool</code></small></td><td align="center" valign="middle"><small>Feature toggle irqInject</small></td></tr>
</table>
</div>

<details>
<summary><sub>Register Map</sub></summary>

<br />

<div align="center">
<table>
<tr><th align="center" valign="middle"><small>Offset</small></th><th align="center" valign="middle"><small>Register</small></th><th align="center" valign="middle"><small>Description</small></th></tr>
<tr><td align="center" valign="middle"><small><code>0x004</code></small></td><td align="center" valign="middle"><small><code>blk</code></small></td><td align="center" valign="middle"><small>block size in the low half, block count in the high half</small></td></tr>
<tr><td align="center" valign="middle"><small><code>0x008</code></small></td><td align="center" valign="middle"><small><code>arg</code></small></td><td align="center" valign="middle"><small>command argument</small></td></tr>
<tr><td align="center" valign="middle"><small><code>0x00C</code></small></td><td align="center" valign="middle"><small><code>cmd</code></small></td><td align="center" valign="middle"><small>transfer mode in the low half; writing the word sends the command in the high half</small></td></tr>
<tr><td align="center" valign="middle"><small><code>0x010</code></small></td><td align="center" valign="middle"><small><code>resp0</code></small></td><td align="center" valign="middle"><small>response bits 31 to 0</small></td></tr>
<tr><td align="center" valign="middle"><small><code>0x014</code></small></td><td align="center" valign="middle"><small><code>resp1</code></small></td><td align="center" valign="middle"><small>response bits 63 to 32</small></td></tr>
<tr><td align="center" valign="middle"><small><code>0x018</code></small></td><td align="center" valign="middle"><small><code>resp2</code></small></td><td align="center" valign="middle"><small>response bits 95 to 64</small></td></tr>
<tr><td align="center" valign="middle"><small><code>0x01C</code></small></td><td align="center" valign="middle"><small><code>resp3</code></small></td><td align="center" valign="middle"><small>response bits 127 to 96</small></td></tr>
<tr><td align="center" valign="middle"><small><code>0x020</code></small></td><td align="center" valign="middle"><small><code>pio</code></small></td><td align="center" valign="middle"><small>PIO data port, four bytes per word</small></td></tr>
<tr><td align="center" valign="middle"><small><code>0x024</code></small></td><td align="center" valign="middle"><small><code>state</code></small></td><td align="center" valign="middle"><small>present state</small></td></tr>
<tr><td align="center" valign="middle"><small><code>0x028</code></small></td><td align="center" valign="middle"><small><code>hctl</code></small></td><td align="center" valign="middle"><small>host control in the low byte, power control in the next</small></td></tr>
<tr><td align="center" valign="middle"><small><code>0x02C</code></small></td><td align="center" valign="middle"><small><code>clk</code></small></td><td align="center" valign="middle"><small>clock control, timeout control and software reset</small></td></tr>
<tr><td align="center" valign="middle"><small><code>0x030</code></small></td><td align="center" valign="middle"><small><code>ints</code></small></td><td align="center" valign="middle"><small>normal interrupt status in the low half, error interrupt status in the high half</small></td></tr>
<tr><td align="center" valign="middle"><small><code>0x034</code></small></td><td align="center" valign="middle"><small><code>inten</code></small></td><td align="center" valign="middle"><small>interrupt status enable, same bit positions as ints</small></td></tr>
<tr><td align="center" valign="middle"><small><code>0x038</code></small></td><td align="center" valign="middle"><small><code>sigen</code></small></td><td align="center" valign="middle"><small>interrupt signal enable, same bit positions as ints</small></td></tr>
<tr><td align="center" valign="middle"><small><code>0x040</code></small></td><td align="center" valign="middle"><small><code>caps</code></small></td><td align="center" valign="middle"><small>capabilities</small></td></tr>
<tr><td align="center" valign="middle"><small><code>0x0F0</code></small></td><td align="center" valign="middle"><small><code>irq_set</code></small></td><td align="center" valign="middle"><small>software interrupt injection mask</small></td></tr>
<tr><td align="center" valign="middle"><small><code>0x0F4</code></small></td><td align="center" valign="middle"><small><code>arch_id</code></small></td><td align="center" valign="middle"><small>architecture identifier</small></td></tr>
<tr><td align="center" valign="middle"><small><code>0x0F8</code></small></td><td align="center" valign="middle"><small><code>cap</code></small></td><td align="center" valign="middle"><small>hardware capability mask</small></td></tr>
<tr><td align="center" valign="middle"><small><code>0x0FC</code></small></td><td align="center" valign="middle"><small><code>ver</code></small></td><td align="center" valign="middle"><small>host controller version in the high half</small></td></tr>
</table>
</div>

</details>

<hr>

<h3>Usage</h3>

```console
$ ran lint sdhci
$ ran test sdhci
$ ran export sdhci -f rdl
```

<hr>

<h3>License</h3>

Licensed under [MIT](LICENSE-MIT), [Apache-2.0](LICENSE-APACHE), or [MulanPSL-2.0](LICENSE-MULAN).
