"""Ordered bookkeeping for the existing fusion execution owner.

This adapts jiarun's bounded four-intermediate/independent-final semantics.
It never plans, publishes commands, or creates another execution owner.
"""
import copy


class WaypointQueue:
    ADD_INTERMEDIATE = 1
    SET_FINAL = 2
    REMOVE_IDS = 3
    CLEAR_ALL = 4
    APPEND_FINAL = 5

    def __init__(self):
        self.intermediates = []
        self.final = None
        self.completed = False
        self.revision = 0

    def clear(self):
        self.intermediates = []
        self.final = None
        self.completed = False
        self.revision += 1

    def points(self):
        return self.intermediates + ([self.final] if self.final else [])

    def active(self):
        if self.final is None or self.completed:
            return None
        return self.intermediates[0] if self.intermediates else self.final

    def apply(self, operation, point=None, before_id='', ids=(), clear_intermediates=True):
        """Validate completely before changing this candidate queue."""
        if operation == self.ADD_INTERMEDIATE:
            if any(item['waypoint_id'] == point['waypoint_id'] for item in self.points()):
                return 'duplicate_waypoint_id'
            if len(self.intermediates) >= 4:
                return 'intermediate_capacity'
            index = len(self.intermediates)
            if before_id:
                found = [i for i, item in enumerate(self.intermediates) if item['waypoint_id'] == before_id]
                if not found:
                    return 'unknown_before_id'
                index = found[0]
            self.intermediates.insert(index, point)
            self.completed = False
        elif operation == self.SET_FINAL:
            if before_id:
                return 'before_id_only_for_intermediate'
            if not clear_intermediates and any(item['waypoint_id'] == point['waypoint_id']
                                               for item in self.intermediates):
                return 'duplicate_waypoint_id'
            if clear_intermediates:
                self.intermediates = []
            self.final = point
            self.completed = False
        elif operation == self.APPEND_FINAL:
            if before_id:
                return 'before_id_only_for_intermediate'
            retained = self.intermediates + ([self.final] if self.final is not None and not self.completed else [])
            if any(item['waypoint_id'] == point['waypoint_id'] for item in retained):
                return 'duplicate_waypoint_id'
            if self.final is not None and not self.completed:
                if len(self.intermediates) >= 4:
                    return 'intermediate_capacity'
                # Preserve the prior destination's execution identity. Moving
                # that same point into the queue must not restart its path.
                self.intermediates.append(self.final)
            self.final = point
            self.completed = False
        elif operation == self.REMOVE_IDS:
            valid_ids = {item['waypoint_id'] for item in self.intermediates}
            if not ids or len(ids) > 4 or len(set(ids)) != len(ids) or not set(ids) <= valid_ids:
                return 'unknown_or_duplicate_intermediate_id'
            self.intermediates = [item for item in self.intermediates if item['waypoint_id'] not in ids]
        elif operation == self.CLEAR_ALL:
            self.clear()
            return None
        else:
            return 'unknown_operation'
        self.revision += 1
        return None

    def reached(self, goal_id):
        point = self.active()
        if not point or point['goal_id'] != goal_id:
            return False
        if self.intermediates:
            self.intermediates.pop(0)
        else:
            self.completed = True
        self.revision += 1
        return True

    def snapshot(self, records):
        def describe(point):
            if point is None:
                return None
            result = copy.deepcopy(point)
            record = records.get(point['goal_id'], {})
            result['status'] = record.get('status', 'queued')
            result['generation'] = record.get('generation')
            return result
        active = self.active()
        return {'revision': self.revision, 'intermediates': [describe(point) for point in self.intermediates],
                'final_goal': describe(self.final), 'has_final': self.final is not None,
                'active_id': active['waypoint_id'] if active else None,
                'active_goal_id': active['goal_id'] if active else None,
                'completed': self.completed}
