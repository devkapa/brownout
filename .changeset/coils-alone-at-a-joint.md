---
"brownout": patch
---

A board where only coils meet no longer builds up current of its own. Since 0.11.0-next.0 the core could lose the slow part of such a board's answer to rounding: 5 V into two coils coupled at 0.99, two plain coils and four resistors read 3.9 A after 0.2 ms, where 67 mA is right, and kept growing. It took a joint that only coils (`inductor`, `coupled_inductor`) lead to, with nothing else on it, and mostly coupled coils; two plain coils in series, one 440 times the other, were off by 1 %. 0.10.0 was right. Such boards now agree with an exact solution, most of them to about ten digits, at the speed they had.
