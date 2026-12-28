"""3D RANS of a quarter of the aircraft (two symmetry planes): snappyHexMesh + simpleFoam (or rhoSimpleFoam for compressible air), k-omega SST with wall functions.
mesh(case, parts), solve(case, U), drag(case) -> drag per part for the whole aircraft."""
import os, re, shutil, subprocess, sys, numpy as np
from axi import w, OF, NU, RHO
from geom import *
R_GAS, GAM, TINF, PINF = 287.05, 1.4, 293.15, 101325.
def sh(case, cmd, log): return subprocess.run(['bash', '-c', OF+f'cd {case} && {cmd} > log.{log} 2>&1']).returncode
def par(cmd, n): return f'mpirun --allow-run-as-root --oversubscribe -np {n} {cmd} -parallel' if n > 1 else cmd
def mesh(case, parts, L, n=1, lev=6, h=.08, y1=.00016, nl=6, grow=1.3, fine=(), half=False):
    shutil.rmtree(case, ignore_errors=True); os.makedirs(case+'/constant/triSurface')
    for k, F in parts.items(): stl(F, f'{case}/constant/triSurface/{k}.stl', k)
    nx, ny = round(4.48/h), round(1.44/h); z0, nz = (-1.44, 2*ny) if half else (0, ny); low = 'far0 { type patch; faces ((0 3 2 1)); }' if half else 'symz { type symmetryPlane; faces ((0 3 2 1)); }'      # half: one symmetry plane only, for air arriving at an angle
    w(case, 'system/blockMeshDict', f'''scale 1; vertices ((-1.44 0 {z0}) (3.04 0 {z0}) (3.04 1.44 {z0}) (-1.44 1.44 {z0}) (-1.44 0 1.44) (3.04 0 1.44) (3.04 1.44 1.44) (-1.44 1.44 1.44));
blocks (hex (0 1 2 3 4 5 6 7) ({nx} {ny} {nz}) simpleGrading (1 1 1)); edges ();
boundary (far {{ type patch; faces ((0 4 7 3) (1 2 6 5) (3 7 6 2) (4 5 6 7)); }} symy {{ type symmetryPlane; faces ((0 1 5 4)); }} {low}); mergePatchPairs ();\n''')
    g = ' '.join(f'{k}.stl {{ type triSurfaceMesh; name {k}; }}' for k in parts); rs = ' '.join(f'{k} {{ level ({lev} {lev+(k in fine)}); patchInfo {{ type wall; }} }}' for k in parts); rr = ' '.join(f'{k} {{ mode distance; levels ((0.006 {lev}) (0.022 {lev-1}) (0.06 {lev-2})); }}' for k in parts)
    w(case, 'system/snappyHexMeshDict', f'''castellatedMesh true; snap true; addLayers true;
geometry {{ {g} wake {{ type searchableBox; min (0 0 {-.13 if half else 0}); max ({1.6*L} 0.13 0.13); }} }}
castellatedMeshControls {{ maxLocalCells 4000000; maxGlobalCells 6000000; minRefinementCells 0; maxLoadUnbalance 0.1; nCellsBetweenLevels 3; features (); refinementSurfaces {{ {rs} }} resolveFeatureAngle 35; refinementRegions {{ {rr} wake {{ mode inside; levels ((1 {lev-3})); }} }} locationInMesh (-0.7123 0.6211 0.6317); allowFreeStandingZoneFaces true; }}
snapControls {{ nSmoothPatch 3; tolerance 2.0; nSolveIter 50; nRelaxIter 5; nFeatureSnapIter 0; }}
addLayersControls {{ relativeSizes false; layers {{ {' '.join(f'{k} {{ nSurfaceLayers {nl}; }}' for k in parts)} }} expansionRatio {grow}; firstLayerThickness {y1}; minThickness {y1/2}; nGrow 0; featureAngle 170; nRelaxIter 5; nSmoothSurfaceNormals 2; nSmoothNormals 3; nSmoothThickness 10; maxFaceThicknessRatio 0.6; maxThicknessToMedialRatio 0.5; minMedianAxisAngle 90; nBufferCellsNoExtrude 0; nLayerIter 40; nRelaxedIter 20; }}
meshQualityControls {{ maxNonOrtho 65; maxBoundarySkewness 20; maxInternalSkewness 4; maxConcave 80; minVol 1e-16; minTetQuality 1e-15; minArea -1; minTwist 0.02; minDeterminant 0.001; minFaceWeight 0.05; minVolRatio 0.01; minTriangleTwist -1; nSmoothScale 4; errorReduction 0.75; relaxed {{ maxNonOrtho 75; }} }} mergeTolerance 1e-7; debug 0;\n''')
    base(case, 180., 10)
    assert sh(case, 'blockMesh', 'block') == 0; assert sh(case, 'snappyHexMesh -overwrite', 'snappy') == 0, open(case+'/log.snappy').read()[-1500:]; sh(case, 'checkMesh', 'check'); s = open(case+'/log.check').read()
    ly = re.findall(r'^(\w+)\s+(\d+)\s+(\d+)\s+([\d.]+)\s+([\d.e-]+)\s+([\d.]+)', open(case+'/log.snappy').read(), re.M); return dict(cells=int(re.search(r'cells:\s+(\d+)', s)[1]), check='OK' if 'Mesh OK' in s else re.findall(r'\*\*\*.*', s), nonorth=re.search(r'non-orthogonality Max: ([\d.]+)', s)[1], layers={l[0]: (int(l[1]), float(l[3]), l[5]) for l in ly})
def base(case, U, its, comp=False, every=None):
    w(case, 'system/controlDict', f'application {"rhoSimpleFoam" if comp else "simpleFoam"}; startFrom latestTime; startTime 0; stopAt endTime; endTime {its}; deltaT 1; writeControl timeStep; writeInterval {every or its}; purgeWrite 0; writeFormat binary; writePrecision 9; runTimeModifiable no;\n')
    e = 'div(phi,e) bounded Gauss upwind; div(phi,Ekp) bounded Gauss upwind; div(phi,K) bounded Gauss upwind; div(phid,p) Gauss limitedLinear 1; div(((rho*nuEff)*dev2(T(grad(U))))) Gauss linear;' if comp else 'div((nuEff*dev2(T(grad(U))))) Gauss linear;'
    w(case, 'system/fvSchemes', '''ddtSchemes { default steadyState; } gradSchemes { default Gauss linear; grad(U) cellLimited Gauss linear 1; grad(e) cellLimited Gauss linear 1; grad(k) cellLimited Gauss linear 1; grad(omega) cellLimited Gauss linear 1; }
divSchemes { default none; div(phi,U) bounded Gauss linearUpwind grad(U); div(phi,k) bounded Gauss limitedLinear 1; div(phi,omega) bounded Gauss limitedLinear 1; '''+e+''' }
laplacianSchemes { default Gauss linear limited 0.5; } interpolationSchemes { default linear; } snGradSchemes { default limited 0.5; } wallDist { method meshWave; }\n''')
    w(case, 'system/fvSolution', 'solvers { p { solver GAMG; smoother DICGaussSeidel; tolerance 1e-9; relTol 0.05; } Phi { solver GAMG; smoother DICGaussSeidel; tolerance 1e-7; relTol 0.01; } "(U|k|omega|e)" { solver PBiCGStab; preconditioner DILU; tolerance 1e-11; relTol 0.05; } }\npotentialFlow { nNonOrthogonalCorrectors 5; }\n'+
      ('SIMPLE { nNonOrthogonalCorrectors 0; consistent no; transonic no; pMinFactor 0.5; pMaxFactor 1.5; } relaxationFactors { fields { p 0.3; rho 0.05; } equations { U 0.6; e 0.5; k 0.5; omega 0.5; } }\n' if comp else 'SIMPLE { nNonOrthogonalCorrectors 0; consistent yes; } relaxationFactors { equations { U 0.8; k 0.6; omega 0.6; } fields { p 0.5; } }\n'))
def fields(case, U, parts, comp, aoa=0.):
    k = 1.5*(.005*U)**2; om = k/(5*NU); wl = '"('+'|'.join(parts)+')"'; sy = '"sym."  { type symmetryPlane; }'; io = lambda v: f'type inletOutlet; inletValue uniform {v}; value uniform {v};'; vec = f'({U*np.cos(aoa)} 0 {U*np.sin(aoa)})'
    def f(n, dim, val, wall, far, cls='volScalarField'): w(case, '0/'+n, f'dimensions {dim}; internalField uniform {val}; boundaryField {{ {wl} {{ {wall} }} "far.*" {{ {far} }} {sy} }}\n', cls)
    p0 = PINF if comp else 0; f('U', '[0 1 -1 0 0 0 0]', vec, 'type noSlip;', f'type freestreamVelocity; freestreamValue uniform {vec};', 'volVectorField'); f('p', '[1 -1 -2 0 0 0 0]' if comp else '[0 2 -2 0 0 0 0]', p0, 'type zeroGradient;', f'type freestreamPressure; freestreamValue uniform {p0};')
    f('k', '[0 2 -2 0 0 0 0]', k, 'type kqRWallFunction; value uniform 0.1;', io(k)); f('omega', '[0 0 -1 0 0 0 0]', om, f'type omegaWallFunction; value uniform {om};', io(om)); f('nut', '[0 2 -1 0 0 0 0]', 5*NU, 'type nutUSpaldingWallFunction; value uniform 0;', 'type calculated; value uniform 0;')
    w(case, 'constant/transportProperties', f'transportModel Newtonian; nu {NU};\n'); w(case, 'constant/turbulenceProperties', 'simulationType RAS; RAS { RASModel kOmegaSST; turbulence on; printCoeffs off; }\n')
    if comp:
        f('T', '[0 0 0 1 0 0 0]', TINF, 'type zeroGradient;', io(TINF)); f('alphat', '[1 -1 -1 0 0 0 0]', 0, 'type compressible::alphatWallFunction; Prt 0.85; value uniform 0;', 'type calculated; value uniform 0;')
        w(case, 'constant/thermophysicalProperties', f'thermoType {{ type hePsiThermo; mixture pureMixture; transport const; thermo hConst; equationOfState perfectGas; specie specie; energy sensibleInternalEnergy; }} mixture {{ specie {{ molWeight 28.964; }} thermodynamics {{ Cp 1004.7; Hf 0; }} transport {{ mu {NU*RHO}; Pr 0.71; }} }}\n')
def solve(case, parts, U, its, n=1, comp=False, every=None, start=None, hot=None, aoa=0.):
    for d in os.listdir(case):
        if (d.isdigit() or d.startswith('processor')) : shutil.rmtree(f'{case}/{d}')
    base(case, U, its, comp, every); fields(case, U, parts, comp, aoa); app = 'rhoSimpleFoam' if comp else 'simpleFoam'
    w(case, 'system/decomposeParDict', f'numberOfSubdomains {n}; method hierarchical; hierarchicalCoeffs {{ n ({n} 1 1); delta 0.001; order xyz; }}\n')
    if start: assert sh(case, f'mapFields {start} -consistent -sourceTime latestTime', 'map') == 0, open(case+'/log.map').read()[-800:]      # start from a settled neighbour
    if hot: warm(case, *hot)
    if n > 1: assert sh(case, 'decomposePar -force', 'dec') == 0, open(case+'/log.dec').read()[-800:]
    if not start:                                                # calm start from uniform flow: first-order and damped (potentialFoam gave absurd wall speeds here, do not use it)
        base(case, U, 40, comp); edit(case, 'fvSchemes', 'linearUpwind grad(U)', 'upwind'); [edit(case, 'fvSolution', *q) for q in ((('U 0.6; e 0.5; k 0.5; omega 0.5', 'U 0.5; e 0.4; k 0.4; omega 0.4'), ('p 0.3; rho 0.05', 'p 0.2; rho 0.05')) if comp else (('U 0.8; k 0.6; omega 0.6', 'U 0.6; k 0.4; omega 0.4'), ('p 0.5;', 'p 0.3;')))]; assert sh(case, par(app, n), 'run0') == 0; base(case, U, its, comp, every)
    sh(case, par(app, n), 'run')
    if n > 1: sh(case, 'reconstructPar -newTimes', 'rec')
def edit(case, f, a, b): t = open(f'{case}/system/{f}').read(); assert a in t; open(f'{case}/system/{f}', 'w').write(t.replace(a, b))
def warm(case, src, t):                                          # compressible start from a settled incompressible run at the same speed
    for f in ('U', 'k', 'omega', 'nut'): shutil.copy(f'{src}/{t}/{f}', f'{case}/0/{f}')
def more(case, its, n, comp=False, every=None):                 # continue a run
    base(case, 180., its, comp, every)
    for f in ('controlDict', 'fvSolution', 'fvSchemes'): pass
    assert n == 1 or os.path.isdir(case+'/processor0'); sh(case, par('rhoSimpleFoam' if comp else 'simpleFoam', n), 'run2')
    if n > 1: sh(case, 'reconstructPar -newTimes', 'rec')
def drag(case, parts, U, t=None, comp=False, detail=False, mult=4):
    """Pressure and wall friction summed over each part, times four quarters. Friction from the wall-function viscosity and the first cell velocity."""
    import pyvista as pv; open(case+'/a.foam', 'w').close(); r = pv.OpenFOAMReader(case+'/a.foam'); ts = [q for q in r.time_values if q > 0]; t = t or ts[-1]; r.set_active_time_value(t); r.cell_to_point_creation = False; r.enable_all_patch_arrays(); M = r.read(); V = M['internalMesh']; o, D = {}, {}
    from scipy.spatial import cKDTree
    cc = V.cell_centers().points; tr = cKDTree(cc); q = .5*RHO*U*U
    for k in parts:
        P = M['boundary'][k]; P = P.compute_normals(cell_normals=True, point_normals=False, consistent_normals=False, auto_orient_normals=False, flip_normals=False) if 'Normals' not in P.cell_data else P; c = P.cell_centers().points; n = np.asarray(P['Normals'], float); S = np.asarray(P.compute_cell_sizes(length=False, volume=False)['Area'], float)
        _, i0 = tr.query(c, k=6); dv = cc[i0]-c[:, None]; h = np.abs(np.einsum('ijk,ik->ij', dv, n)); lat = np.linalg.norm(dv-np.einsum('ijk,ik->ij', dv, n)[..., None]*n[:, None], axis=2); j = np.argmin(h+3*lat, 1); a = np.arange(len(c)); i = i0[a, j]; y = np.maximum(h[a, j], 1e-7); sg = np.sign(np.einsum('ij,ij->i', dv[a, j], n)); no = n*sg[:, None]      # no points into the air
        u = np.asarray(V['U'])[i]; ut = u-np.einsum('ij,ij->i', u, no)[:, None]*no; rho = np.asarray(V['p'])[i]/(R_GAS*np.asarray(V['T'])[i]) if comp else RHO; mu = NU*RHO; tau = ((mu+rho*np.asarray(P['nut']))/y)[:, None]*ut if 0 else (np.atleast_1d(mu+rho*np.asarray(P['nut']))/y)[:, None]*ut
        p = np.asarray(P['p'])-PINF if comp else RHO*np.asarray(P['p']); fp = -(p*no[:, 0]*S).sum()*mult; fv = (tau[:, 0]*S).sum()*mult; yp = y*np.sqrt(np.linalg.norm(tau, axis=1)/np.mean(rho))/NU; o[k] = dict(D=fp+fv, Dp=fp, Dv=fv, area=S.sum()*mult, Fz=float((-p*no[:, 2]*S+tau[:, 2]*S).sum()*mult), close=float((no*S[:, None]).sum(0)[0]), yp=float(np.median(yp)))
        if detail: P.cell_data['Cp'] = p/q; D[k] = P
    o['total'] = sum(v['D'] for v in o.values()); o['CdA_mm2'] = o['total']/q*1e6; return (o, D, V) if detail else o
def history(case, parts, U, **k):
    ts = sorted(int(d) for d in os.listdir(case) if d.isdigit() and d != '0'); return [(t, round(drag(case, parts, U, t, **k)['CdA_mm2'], 1)) for t in ts]
