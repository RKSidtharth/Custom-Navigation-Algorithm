
## Scan reuse and map changes
Boundary Lookup JPS stores obstacle boundaries to accelerate detection of jump points and investigates dynamic maps. Our prototype instead stores a bounded set of query-observed ray endpoints and invalidates whole stripes. Both exploit the same underlying geometry. An advantage requires direct comparison. [Traish and Tulip](https://researchoutput.csu.edu.au/en/publications/optimization-using-boundary-lookup-jump-point-search/)

Constrained JPS, block scanning and JPS+ are additional comparators. See RESEARCH_GAP_ANALYSIS.md for sources and the other search families. CN110967015B discusses path planning with JPS-related preprocessing. CN110975288B concerns geometric-container compression in jump-point search. These publications identify overlap in subject matter. A claim-by-claim patent review remains open.
