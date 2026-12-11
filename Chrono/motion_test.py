import pychrono as chrono
import pychrono.fea as fea
import pychrono.irrlicht as chronoirr
from model2_test import Model2
import pandas as pd


print("Cable with moving end - PyChrono 9.0.0")

# Create system
sys = chrono.ChSystemSMC()
sys.SetGravitationalAcceleration(chrono.ChVector3d(0, -9.81, 0))

#floor = chrono.ChBodyEasyBox(10, 0.2, 10, 1000)
#floor.SetPos(chrono.ChVector3d(0, 0, 0))
#floor.SetFixed(True)
#floor.GetVisualShape(0).SetColor(chrono.ChColor(0.9, 0.9, 0.9))
mesh = fea.ChMesh()

# Create model
model = Model2(sys, mesh)
sys.Add(mesh)

# Simple visualization for PyChrono 9.0.0
vis_beam = chrono.ChVisualShapeFEA(mesh)
vis_beam.SetFEMdataType(chrono.ChVisualShapeFEA.DataType_ELEM_BEAM_MZ)
vis_beam.SetColorscaleMinMax(-0.01, 0.01)
vis_beam.SetSmoothFaces(True)
mesh.AddVisualShapeFEA(vis_beam)

# Additional node visualization
vis_nodes = chrono.ChVisualShapeFEA(mesh)
vis_nodes.SetFEMglyphType(chrono.ChVisualShapeFEA.GlyphType_NODE_DOT_POS)
vis_nodes.SetFEMdataType(chrono.ChVisualShapeFEA.DataType_NONE)
vis_nodes.SetSymbolsThickness(0.006)
vis_nodes.SetSymbolsScale(0.01)
vis_nodes.SetZbufferHide(False)
mesh.AddVisualShapeFEA(vis_nodes)

# Irrlicht visualization
vis = chronoirr.ChVisualSystemIrrlicht()
vis.AttachSystem(sys)
vis.SetWindowSize(1024,768)
vis.SetWindowTitle('Moving Cable Test')
vis.Initialize()
vis.AddSkyBox()
vis.AddCamera(chrono.ChVector3d(0.5, 0.5, 1.5))
vis.AddTypicalLights()

# Solver
solver = chrono.ChSolverSparseQR()
sys.SetSolver(solver)
solver.SetVerbose(False)

step = 0
simulation_time = 0.0
print_interval = 25
time_step = 0.005


print("Starting simulation...")
print("Time(s) | Start_X | Start_Y | Start_Z | End_X | End_Y | End_Z | Pitch° | Yaw° | Start_Tension | End_Tension")
print("-" * 100)

samples = []

while vis.Run():
    # Update the visualization
    vis.BeginScene()
    vis.Render()
    vis.EndScene()

    model.update_motion(time_step)

    # Advance the simulation
    sys.DoStepDynamics(time_step)

    # Update counters
    simulation_time += time_step
    step += 1

    if step % print_interval == 0:
        data = model.PrintBodyPosition(simulation_time)
        samples.append(data)
        # Print formatted readings
        print(f"{simulation_time:6.2f}s | Start:({data['Start_X']:5.3f},{data['Start_Y']:5.3f},{data['Start_Z']:5.3f}) | End:({data['End_X']:5.3f},{data['End_Y']:5.3f},{data['End_Z']:5.3f}) | Pitch:{data['Pitch']:6.1f}° | Yaw:{data['Yaw']:6.1f}° | Start tension:{data['Start_Tension']:6.2f}N | End tension:{data['End_Tension']:6.2f}N")

# Save the simulation data to CSV
if samples:
    df = pd.DataFrame(samples)
    df.to_csv("fixed_tether_results.csv", index=False)
    print(f"\nSaved {len(df)} samples to fixed_tether_results.csv")
else:
    print("No simulation data were collected")

print("Simulation finished.")
