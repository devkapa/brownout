---
"brownout": patch
---

Core: an edit made while the circuit runs takes effect everywhere at once.

- A DC source in series with a running generator (sine, triangle, ramp or a pulse on its slope), set with `setParams`, now changes all it feeds right away. Dividers, RC networks and chip inputs behind it kept the old voltage until the generator's next corner, and with a sine they kept it for good.
- A chip input straight on such a generator switches where the new voltage crosses its threshold, and so does one whose own supply was set.
- A switch or a source changed after `advanceFor` stopped short of its target no longer acts from before the change. A capacitor could lose the charge it had taken in the step under way.
