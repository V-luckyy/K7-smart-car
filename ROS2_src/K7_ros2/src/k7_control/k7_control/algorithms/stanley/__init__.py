from k7_control.core import stanley

class Tracker:
    def __init__(self,params):
        self.params=params

    def reset(self):
        pass

    def step(self,observation,reference,dt):
        return stanley(reference['path'], observation['pose'], reference['speed_limit'],
                       observation['speed'], observation['angles'], observation['ranges'], self.params)
