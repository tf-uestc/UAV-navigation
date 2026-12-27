"""Planning sensitivity for one paired contrast. No observations generated or fitted."""
import math
import numpy as np

from .summarize import export

ALPHA = .05
NMAX = 1200


def binomial(n,p):
    if p == 0 or p == 1:
        w = np.zeros(n+1)
        w[0 if p==0 else n] = 1.
        return w
    if not 0 < p < 1:
        raise ValueError("binomial argument")
    # Relative probabilities anchored in log space avoid factorial overflow.
    k = np.arange(1,n+1,dtype=float)
    logits = np.r_[0.,np.cumsum(np.log((n-k+1)/k)+math.log(p/(1-p)))]
    w = np.exp(logits-logits.max())
    return w/w.sum()


def critical(n,alpha=ALPHA):
    """Largest lower-tail win count still significant under the two-sided exact null."""
    tail = np.cumsum(binomial(n,.5))
    return int(np.searchsorted(tail,alpha/2+1e-14,side="right")-1)


def conditional(n,threshold,p):
    if threshold < 0:
        return 0.
    mass = binomial(n,p)
    return float(mass[:threshold+1].sum()+mass[n-threshold:].sum())


def tests(n):
    for wins in range(n+1):
        for losses in range(n-wins+1):
            k = wins+losses
            lo = min(wins,losses)
            p = min(1.,2*sum(math.comb(k,i) for i in range(lo+1))/2**k)
            yield dict(tasks=n,wins=wins,losses=losses,ties=n-k,delta=(wins-losses)/n,
                       exact_p=p,reject=p<=ALPHA)


def planning():
    cutoffs = [critical(k) for k in range(NMAX+1)]
    for disc in (.1,.2,.3):
        distributions = [binomial(k,disc) for k in range(NMAX+1)]
        for effect in (0.,.02,.05,.08,.10,.15):
            if effect > disc:
                continue
            p = (1+effect/disc)/2
            success = np.array([conditional(k,c,p) for k,c in enumerate(cutoffs)])
            power = np.array([dist@success[:i+1] for i,dist in enumerate(distributions)])
            hits = np.flatnonzero(power>=.8)
            yield dict(discordance=disc,effect=effect,conditional_win=p,
                       power_51=float(power[51]),power_102=float(power[102]),power_204=float(power[204]),
                       first80=int(hits[0]) if hits.size else None,cap=NMAX)


def main():
    result = export("power",planning())
    pairs = export("discordant",tests(51))
    print("scenarios",len(result),"outcomes",len(pairs))
    assert max(r["power_51"] for r in result if r["effect"]==0) < .05
    assert min(r["wins"] for r in pairs if r["wins"]>r["losses"] and r["reject"])==6


if __name__ == "__main__":
    main()
