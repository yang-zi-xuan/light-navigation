package org.robotworkspace.phonegps;

/** Compare competing walking routes against the same converted GNSS fixes. */
final class WalkingRouteHandoff {
    enum Decision { WAIT, KEEP, SWITCH, REPLAN }
    private final WalkingRouteMatch.Evidence evidence = new WalkingRouteMatch.Evidence(3, 6000);
    private final WalkingRouteMatch.Evidence switchEvidence = new WalkingRouteMatch.Evidence(4, 9000);
    private String provider;
    void observeProvider(String name) {
        if (provider != null && !provider.equals(name)) {
            evidence.reset(); switchEvidence.reset();
        }
        provider = name;
    }
    private long lastFix;
    private final double initialOldArc, initialNewArc, entryLength;

    WalkingRouteHandoff(long offeredFixMs, double oldArc, double newArc, double entryLength) {
        lastFix = offeredFixMs;
        this.entryLength = entryLength;
        initialOldArc = oldArc;
        initialNewArc = newArc;
    }

    Decision compare(long fixMs, double accuracy, double committedArc, double oldArc, double oldOffset,
                     double newArc, double newOffset, double distanceFromPlanOrigin, double entryDistance) {
        // The fix which produced the candidate and duplicates do not demonstrate a better fit.
        if (fixMs <= lastFix) return Decision.WAIT;
        lastFix = fixMs;
        double tolerance = Math.max(25, 1.5 * accuracy);
        double margin = WalkingRouteMatch.uncertaintyMargin(accuracy);
        double separation = Math.max(5, accuracy);
        boolean oldFar = oldOffset > tolerance + margin;
        boolean newNear = newOffset <= tolerance;
        boolean behind = committedArc - oldArc > Math.max(30, 1.5 * accuracy) + margin;

        // On the same road lateral distances can be identical. A sustained retreat on the old
        // route (or a projection stalled at its end) paired with forward progress on the new
        // route supplies directional evidence. No compass or robot-body heading is required.
        boolean reverseTravel = behind && newArc - initialNewArc >= separation
                && oldArc <= initialOldArc + separation * 0.5;
        // AMap sometimes snaps the start of a walking route onto a road some distance away.
        // A fix near the requested origin or its finite connector can validate an entry before
        // reaching the road, provided that the entry is distinctly closer than the old route.
        boolean betterEntry = oldFar && !newNear && oldOffset - entryDistance >= Math.max(10, 1.5 * accuracy)
                && onEntryConnector(distanceFromPlanOrigin, entryDistance, separation);
        Decision vote;
        double gain = oldOffset - newOffset;
        boolean forwardOnCandidate = newArc - initialNewArc >= separation && distanceFromPlanOrigin >= separation;
        boolean distinctlyBetter = gain >= tolerance + margin && newOffset <= Math.max(5, accuracy);
        if (betterEntry || (newNear && ((oldFar && gain >= separation && (forwardOnCandidate || distinctlyBetter))
                || reverseTravel))) {
            vote = Decision.SWITCH;
        } else if (!behind && oldOffset <= tolerance && (!newNear || oldOffset <= newOffset + separation)) {
            vote = Decision.KEEP;
        } else if (oldFar && !newNear && distanceFromPlanOrigin > Math.max(30, 2 * accuracy)) {
            // We have left the area used for the candidate, so a new query can provide new geometry.
            vote = Decision.REPLAN;
        } else {
            evidence.reset(); switchEvidence.reset();
            return Decision.WAIT;
        }
        if (vote == Decision.SWITCH) {
            evidence.reset();
            return switchEvidence.observe(vote.ordinal(), fixMs) ? vote : Decision.WAIT;
        }
        switchEvidence.reset();
        return evidence.observe(vote.ordinal(), fixMs) ? vote : Decision.WAIT;
    }

    private boolean onEntryConnector(double fromOrigin, double toEntry, double uncertainty) {
        if (entryLength <= 0 || Double.isNaN(toEntry) || Double.isInfinite(toEntry)) return false;
        if (fromOrigin <= uncertainty || toEntry <= uncertainty) return true;
        // Along-track and cross-track distances to the finite origin-to-entry segment.
        double along = (fromOrigin * fromOrigin + entryLength * entryLength - toEntry * toEntry) / (2 * entryLength);
        return along >= 0 && along <= entryLength
                && fromOrigin * fromOrigin - along * along <= uncertainty * uncertainty;
    }
}
