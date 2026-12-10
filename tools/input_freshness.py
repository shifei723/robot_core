"""Bound source time and receipt time independently; no ROS dependency."""
import math

class FreshInput:
    def __init__(self,max_age=.5,future_tolerance=.05):
        self.max_age=max_age;self.future_tolerance=future_tolerance
        self.source=None;self.receipt=None;self.clock=None

    def accept(self,source,now):
        if not math.isfinite(source) or not math.isfinite(now):return False
        if self.clock is not None and now<self.clock-.05:
            self.source=self.receipt=None
        self.clock=now
        if source<=0 or not -self.future_tolerance<=now-source<=self.max_age:return False
        if self.source is not None and source<=self.source:return False
        self.source=source;self.receipt=now
        return True

    def fresh(self,now):
        return (self.source is not None and self.receipt is not None and
                -self.future_tolerance<=now-self.source<=self.max_age and
                0<=now-self.receipt<=self.max_age)
