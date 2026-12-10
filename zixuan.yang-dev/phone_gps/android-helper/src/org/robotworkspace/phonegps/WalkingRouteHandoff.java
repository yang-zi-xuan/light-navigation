package org.robotworkspace.phonegps;

/** Compare competing walking routes against the same converted GNSS fixes. */
final class WalkingRouteHandoff {
    enum Decision { WAIT, KEEP, SWITCH, REPLAN }
    private final WalkingRouteMatch.Evidence evidence = new WalkingRouteMatch.Evidence(3, 6000);
    private final long lastFixAtOffer;
    private long lastFix;
    private final double initialOldArc, initialNewArc;

    WalkingRouteHandoff(long offeredFixMs, double oldArc, double newArc) {
        lastFix = lastFixAtOffer = offeredFixMs;
        initialOldArc = oldArc;
        initialNewArc = newArc;
    }

    Decision compare(long fixMs, double accuracy, double committedArc, double oldArc, double oldOffset,
                     double newArc, double newOffset, double distanceFromPlanOrigin) {
        // The fix which produced the candidate and duplicates do not demonstrate a better fit.
        if (fixMs <= lastFixAtOffer || fixMs <= lastFix) return Decision.WAIT;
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
        Decision vote;
        if (newNear && ((oldFar && oldOffset - newOffset >= separation) || reverseTravel)) {
            vote = Decision.SWITCH;
        } else if (!behind && oldOffset <= tolerance && (!newNear || oldOffset <= newOffset + separation)) {
            vote = Decision.KEEP;
        } else if (oldFar && !newNear && distanceFromPlanOrigin > Math.max(30, 2 * accuracy)) {
            // We have left the area used for the candidate, so a new query can provide new geometry.
            vote = Decision.REPLAN;
        } else {
            evidence.reset();
            return Decision.WAIT;
        }
        return evidence.observe(vote.ordinal(), fixMs) ? vote : Decision.WAIT;
    }
}
