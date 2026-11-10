# Bilateral contact sphere center fixture

This fixture placed the 30 mm sphere at the 185 mm wrist contact center in the live Gazebo model, then closed the physical jaws and reopened them. It issued no attachment command. The recorder captured source-stamped contact positions, normals, depths and target truth. Gazebo's contact header was empty. Comparison with independently recorded target truth verified the contact positions and normals in world coordinates for this setup.

The replay runs the production estimator on contact samples during closure. It pairs each with the nearest recorded target truth within 20 ms of simulated time. All 598 paired samples were accepted. Median center error was 0.133 mm, maximum error 0.142 mm and median disagreement between the two finger estimates 0.389 mm. The fixture isolates the geometry and does not assess placement or motion accuracy.

Extract contact_trace.zip into a fixture directory to replay. Original local paths in the scripts are retained for provenance.
