import numpy as np
from scipy.optimize import fsolve
import math as m

def calculate_tension(span, length, diameter, density):
    g = 9.81
    radius = diameter / 2
    cross_section_area = m.pi *(radius**2)

    massa_l = cross_section_area * density
    peso_l = massa_l * g

    def length_error(a):
        return 2 * a * np.sinh(span/(2*a)) - length

    a_solution = fsolve(length_error, 1)
    a = a_solution[0]

    y_max = a * np.cosh(span / (2*a))
    maximum_force = peso_l * y_max

    stress = (maximum_force/cross_section_area) / 1e6 # Output in MPa

    return maximum_force, stress

span = 1
length = 2
diameter = 0.015
density = 1000

resulting_force, resulting_stress = calculate_tension(span,length,diameter,density)

if resulting_force is not None:
    print("Calculation results:")
    print(f"Maximum tip force: {resulting_force:.2f} Newtons")
    print(f"Stress:    {resulting_stress:.2f} MPa")
