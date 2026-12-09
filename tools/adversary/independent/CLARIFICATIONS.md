# What the independent writer was told after the first comparison (all of it)

First comparison on the 551 external-model scenarios: 95 scenarios disagreed. Every disagreement was traced to a place where the rule text does not decide the behaviour. We answered with these clarifications (taken from the source's own comments); the writer changed only the marked lines.

Round 1 (table decision): (1) a newer segment round inside the window moves the table round forward first, before the request/release decision, even if that decision then refuses; (2) a release is accepted from a holder in either direction and clears both sets; when nobody holds the segment the table round goes up by one; (3) a request is refused with -14 only if holders of the opposite direction other than the sender itself exist; (4) the slot of a refused message is not defined. Result: 49 scenarios still disagreed, all in the replay cache.

Round 2 (full replay cache): slot-array model, lowest free slot first; the oldest entry is the one furthest behind the clock, lowest slot on equal rounds; an outside-window oldest entry is replaced without a floor; otherwise the sender with most entries pays (the inserting sender wins a tie, among other tied senders the first found scanning slots); the payer's floor needs room in the 9-entry floor table, else the message is refused with nothing else changed. Result: 8 scenarios still disagreed.

Round 3 (expiry): when the clock moves forward, cache entries and floors older than new_clock - W are removed. Result: 0 disagreements on the 551 scenarios.

Reading of this list: the header text of the entry does not say (a) whether the table round moves when the decision refuses, (b) what a release by a holder of the other direction does, (c) the tie-breaks of the full-cache rule, (d) that floors expire. These are documentation gaps of the header, not bugs found; but they mean the writer needed these answers and the three-way agreement before this is not independent of the entry's code in these points.
