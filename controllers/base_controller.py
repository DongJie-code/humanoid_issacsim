"""Small control contract: scenario logic is independent of a policy backend."""
from abc import ABC, abstractmethod


class BaseController(ABC):
    @abstractmethod
    def navigate(self, target, phase): ...

    @abstractmethod
    def reach(self, target, phase): ...

    @abstractmethod
    def grasp(self): ...

    @abstractmethod
    def release(self): ...

    @abstractmethod
    def stand(self, seconds): ...
