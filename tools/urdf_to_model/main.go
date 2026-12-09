// Command urdf_to_model turns the G2 URDF chains into Viam KinematicModel JSON, the typed model
// the arm models serve from get_kinematic_model, and checks that the JSON gives the same forward
// kinematics as the URDF it came from.
//
// It needs go.viam.com/rdk (v1.19.0 or later). From a Go module that requires it:
//
//	go run ./path/to/urdf_to_model src/agibot_g2/urdf src/agibot_g2/models
package main

import (
	"fmt"
	"math/rand"
	"os"
	"path/filepath"
	"strings"

	"google.golang.org/protobuf/encoding/protojson"

	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/spatialmath"
)

func main() {
	if len(os.Args) != 3 {
		fmt.Fprintln(os.Stderr, "usage: urdf_to_model URDF_DIR OUT_DIR")
		os.Exit(2)
	}
	if err := run(os.Args[1], os.Args[2]); err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(1)
	}
}

func run(in, out string) error {
	files, err := filepath.Glob(filepath.Join(in, "*.urdf"))
	if err != nil {
		return err
	}
	if err := os.MkdirAll(out, 0o755); err != nil {
		return err
	}
	for _, f := range files {
		name := strings.TrimSuffix(filepath.Base(f), ".urdf")
		urdf, err := referenceframe.ParseModelXMLFile(f, name, nil)
		if err != nil {
			return fmt.Errorf("%s: %w", f, err)
		}
		pb, err := referenceframe.ModelToProto(urdf)
		if err != nil {
			return fmt.Errorf("%s: %w", f, err)
		}
		back, err := referenceframe.ModelFromProto(pb, name)
		if err != nil {
			return fmt.Errorf("%s: reading the model back: %w", f, err)
		}
		if err := sameKinematics(urdf, back); err != nil {
			return fmt.Errorf("%s: %w", f, err)
		}
		js, err := protojson.MarshalOptions{Multiline: true, Indent: "  "}.Marshal(pb)
		if err != nil {
			return err
		}
		dst := filepath.Join(out, name+".json")
		if err := os.WriteFile(dst, append(js, '\n'), 0o644); err != nil {
			return err
		}
		fmt.Println("wrote", dst)
	}
	return nil
}

func sameKinematics(a, b referenceframe.Model) error {
	if len(a.DoF()) != len(b.DoF()) {
		return fmt.Errorf("DoF %d vs %d", len(a.DoF()), len(b.DoF()))
	}
	r := rand.New(rand.NewSource(1))
	for n := 0; n < 200; n++ {
		in := make([]referenceframe.Input, len(a.DoF()))
		for i, l := range a.DoF() {
			in[i] = l.Min + r.Float64()*(l.Max-l.Min)
		}
		pa, err := a.Transform(in)
		if err != nil {
			return err
		}
		pb, err := b.Transform(in)
		if err != nil {
			return err
		}
		if d := pa.Point().Distance(pb.Point()); d > 1e-6 {
			return fmt.Errorf("end positions differ by %g mm", d)
		}
		ga, err := a.Geometries(in)
		if err != nil {
			return err
		}
		gb, err := b.Geometries(in)
		if err != nil {
			return err
		}
		if len(ga.Geometries()) != len(gb.Geometries()) {
			return fmt.Errorf("%d vs %d geometries", len(ga.Geometries()), len(gb.Geometries()))
		}
		for _, g := range ga.Geometries() {
			h := gb.GeometryByName(g.Label())
			if h == nil {
				return fmt.Errorf("geometry %q missing", g.Label())
			}
			if !spatialmath.GeometriesAlmostEqual(g, h) {
				return fmt.Errorf("geometry %q differs", g.Label())
			}
		}
	}
	return nil
}
