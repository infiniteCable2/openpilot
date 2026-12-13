// Offline keyword worker built against Techo5. One result byte per 50 ms of PCM.
package main

import (
	"crypto/sha256"
	"encoding/binary"
	"fmt"
	"io"
	"os"
	"path/filepath"

	"github.com/HuskerMinion/techo5/echod/internal/lib/mwwfront"
	"github.com/zserge/microwakeword"
)

type keyword struct {
	name   string
	hash   string
	step   int
	cutoff float64
	bit    byte
}

var nova = keyword{"nova.tflite", "8ea25dba2eb895229484f214034e2961deee186df4d710a363ba2410883f9b53", 20, .90, 1}
var stop = keyword{"stop.tflite", "b5a18c4ad681a89950dfade31011e1631bdcb333e93c84519a1a63ff4f071146", 10, .70, 2}

type detector struct {
	front   *mwwfront.Frontend
	model   *microwakeword.Detector
	samples []int16
	bit     byte
}

func load(dir string, k keyword) (*detector, error) {
	path := filepath.Join(dir, k.name)
	data, err := os.ReadFile(path)
	if err != nil || fmt.Sprintf("%x", sha256.Sum256(data)) != k.hash {
		return nil, fmt.Errorf("missing or unexpected %s", k.name)
	}
	model, err := microwakeword.NewDetector(microwakeword.Config{
		ModelPath: path, FeaturesStepMs: k.step, ProbabilityCutoff: k.cutoff, SlidingWindowSize: 5,
	})
	if err != nil {
		return nil, err
	}
	return &detector{front: mwwfront.New(k.step), model: model, bit: k.bit}, nil
}

func (d *detector) feed(pcm []int16) (byte, error) {
	d.samples = append(d.samples, pcm...)
	var hit byte
	for len(d.samples) >= d.front.WindowSamples() {
		frame := make([]int8, mwwfront.Channels)
		mwwfront.Quantize(d.front.ProcessFrame(d.samples[:d.front.WindowSamples()]), frame)
		// The detector accumulates its own stride. Keep processing after a hit.
		if d.model.ProcessFeatures([][]int8{frame}) {
			hit = d.bit
		}
		if err := d.model.Err(); err != nil {
			return 0, err
		}
		d.samples = d.samples[d.front.StepSamples():]
	}
	return hit, nil
}

func run(input io.Reader, output io.Writer, models []*detector) error {
	var pcm [800]int16
	for {
		if err := binary.Read(input, binary.LittleEndian, &pcm); err != nil {
			if err == io.EOF {
				return nil
			}
			return err
		}
		var hits byte
		for _, model := range models {
			value, err := model.feed(pcm[:])
			if err != nil {
				return err
			}
			hits |= value
		}
		if _, err := output.Write([]byte{hits}); err != nil {
			return err
		}
	}
}

func main() {
	if len(os.Args) != 3 || (os.Args[2] != "both" && os.Args[2] != "stop") {
		os.Exit(2)
	}
	keys := []keyword{stop}
	if os.Args[2] == "both" {
		keys = append(keys, nova)
	}
	var models []*detector
	for _, key := range keys {
		model, err := load(os.Args[1], key)
		if err != nil {
			os.Exit(3)
		}
		models = append(models, model)
	}
	// Announce readiness only after every requested model has been verified and loaded.
	if _, err := os.Stdout.Write([]byte{0x80}); err != nil {
		os.Exit(4)
	}
	if err := run(os.Stdin, os.Stdout, models); err != nil {
		os.Exit(4)
	}
}
