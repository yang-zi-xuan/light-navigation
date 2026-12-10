package org.robotworkspace.phonegps;

/** Geometric route progress. Confirm transitions using independent phone fixes, never timer ticks. */
final class WalkingRouteMatch {
    enum Deviation { ON_ROUTE, CHECKING, OFF_ROUTE }

    static final class Evidence {
        private final int samples;
        private final long minSpanMs;
        private int value = -1, count;
        private long firstMs, lastMs;

        Evidence(int samples, long minSpanMs) {
            this.samples = samples;
            this.minSpanMs = minSpanMs;
        }
        void reset() { value = -1; count = 0; }

        boolean observe(int candidate, long fixMs) {
            if (candidate != value || fixMs < lastMs || fixMs - lastMs > 45000) {
                value = candidate; count = 1; firstMs = lastMs = fixMs;
            } else if (fixMs > lastMs) {
                count++; lastMs = fixMs;
            }
            return count >= samples && lastMs - firstMs >= minSpanMs;
        }
    }

    final Evidence arrival = new Evidence(2, 0);
    private final Evidence departure = new Evidence(3, 6000);
    private final Evidence crossing = new Evidence(2, 1000);
    int step;
    double arc;

    static double uncertaintyMargin(double accuracy) {
        return Math.max(5, Math.min(15, accuracy * 0.5));
    }

    Deviation deviation(double crossTrack, double rawArc, double accuracy, long fixMs) {
        double margin = uncertaintyMargin(accuracy);
        boolean outside = crossTrack > Math.max(25, accuracy * 1.5) + margin;
        boolean behind = arc - rawArc > Math.max(30, accuracy * 1.5) + margin;
        if (!outside && !behind) {
            departure.reset();
            return Deviation.ON_ROUTE;
        }
        return departure.observe(behind ? 1 : 0, fixMs) ? Deviation.OFF_ROUTE : Deviation.CHECKING;
    }

    void advance(int rawStep, double rawArc, double currentEnd, double candidateStart,
                 double candidateEnd, double accuracy, long fixMs) {
        if (rawStep > step) {
            // Do not let a single fix across an intersection lock the matcher onto its next leg.
            double beyond = Math.min(Math.max(2, accuracy * 0.5), (candidateEnd - candidateStart) / 3);
            if (rawArc >= candidateStart + beyond) {
                if (crossing.observe(rawStep, fixMs)) step = rawStep;
            } else {
                crossing.reset();
            }
        } else {
            crossing.reset();
        }
        arc = Math.max(arc, rawStep > step ? Math.min(rawArc, currentEnd) : rawArc);
    }

    boolean arrived(double accuracy, double destinationDistance, double remaining, long fixMs) {
        if (accuracy <= 20 && destinationDistance <= 15 && remaining <= 25)
            return arrival.observe(1, fixMs);
        arrival.reset();
        return false;
    }
}
