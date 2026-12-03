"""Fitting core for Mesh to Solid.

Pure Python + numpy, no Fusion imports. Every length is in millimetres; conversion to and
from Fusion's centimetres happens only in the add-in.
"""

from .mesh import Mesh
from .units import CM_TO_MM, MM_TO_CM, scaled_tolerance

__all__ = ['Mesh', 'CM_TO_MM', 'MM_TO_CM', 'scaled_tolerance']
