"""Portable backend contracts; no checkpoint downloads or accelerator required."""
import sys
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from PIL import Image

from visual_tracker.vlm_server import (
    CLASS_CODES, DEFAULT_MODEL, MLXBackend, TRANSFORMERS_MODEL, TRANSFORMERS_REVISION,
    TransformersBackend, make_backend,
)


class BackendSelectionTests(unittest.TestCase):
    def test_platform_defaults_and_explicit_override(self):
        for system, machine, expected in (
            ("Darwin", "arm64", MLXBackend), ("Darwin", "x86_64", TransformersBackend),
            ("Windows", "AMD64", TransformersBackend), ("Linux", "aarch64", TransformersBackend),
        ):
            with self.subTest(system=system, machine=machine), patch("visual_tracker.vlm_server.platform.system", return_value=system), patch("visual_tracker.vlm_server.platform.machine", return_value=machine):
                self.assertIsInstance(make_backend(), expected)
                self.assertIsInstance(make_backend("transformers"), TransformersBackend)
                self.assertIsInstance(make_backend("mlx"), MLXBackend)

    def test_revision_device_and_checkpoint_validation(self):
        self.assertEqual(make_backend("mlx").model_name, DEFAULT_MODEL)
        backend = make_backend("transformers")
        self.assertEqual((backend.model_name, backend.revision), (TRANSFORMERS_MODEL, TRANSFORMERS_REVISION))
        self.assertIsNone(make_backend("transformers", "custom-qwen").revision)
        self.assertEqual(make_backend("transformers", revision="commit", device="cpu").revision, "commit")
        for args in (("transformers", DEFAULT_MODEL), ("unknown",)):
            with self.assertRaises(ValueError):
                make_backend(*args)
        with self.assertRaises(ValueError):
            make_backend("mlx", device="cpu")


class TransformersTests(unittest.TestCase):
    def setUp(self):
        import torch
        self.torch = torch
        self.tokens = {code: index for index, code in enumerate(CLASS_CODES)}
        inverse = {token: code for code, token in self.tokens.items()}
        self.processor = Mock()
        self.processor.tokenizer = SimpleNamespace(
            encode=lambda code, **kwargs: [self.tokens[code]], decode=lambda ids: inverse[ids[0]],
        )
        self.processor.image_processor = SimpleNamespace(
            patch_size=16, to_dict=lambda: {"size": {"shortest_edge": 1024, "longest_edge": 147456}},
        )
        self.processor.apply_chat_template.return_value = "formatted prompt"
        self.model = Mock()
        self.model.to.return_value = self.model
        self.model.eval.return_value = self.model
        self.loader = Mock(return_value=self.model)
        self.processor_loader = Mock(return_value=self.processor)
        self.modules = {"transformers": SimpleNamespace(
            AutoProcessor=SimpleNamespace(from_pretrained=self.processor_loader),
            Qwen3_5ForConditionalGeneration=SimpleNamespace(from_pretrained=self.loader),
        )}

    def load(self, device="auto", cuda=False, bf16=False):
        backend = TransformersBackend(device=device)
        with (
            patch.dict(sys.modules, self.modules),
            patch("visual_tracker.vlm_server.version", return_value="test-version"),
            patch.object(self.torch.cuda, "is_available", return_value=cuda),
            patch.object(self.torch.cuda, "is_bf16_supported", return_value=bf16) as supports_bf16,
        ):
            backend.load()
            backend.load()
        if backend.device == "cuda":
            supports_bf16.assert_called_once_with(including_emulation=False)
        else:
            supports_bf16.assert_not_called()
        return backend

    def test_cpu_load_is_resident_pinned_and_remote_code_disabled(self):
        backend = self.load()
        self.loader.assert_called_once()
        self.assertEqual(backend.device, "cpu")
        self.assertIs(self.loader.call_args.kwargs["dtype"], self.torch.float32)
        for loader in (self.loader, self.processor_loader):
            self.assertEqual(loader.call_args.args[0], TRANSFORMERS_MODEL)
            self.assertEqual(loader.call_args.kwargs["revision"], TRANSFORMERS_REVISION)
            self.assertIs(loader.call_args.kwargs["trust_remote_code"], False)
        self.assertEqual(
            self.processor_loader.call_args.kwargs["size"],
            {"shortest_edge": 32 * 32, "longest_edge": 384 * 384},
        )
        self.assertIs(self.processor.apply_chat_template.call_args.kwargs["enable_thinking"], False)
        self.assertIsNotNone(backend.prompt_hash)

    def test_cuda_dtype_and_unavailable_explicit_cuda(self):
        backend = self.load(cuda=True, bf16=True)
        self.assertEqual(backend.device, "cuda")
        self.assertIs(self.loader.call_args.kwargs["dtype"], self.torch.bfloat16)
        self.load(cuda=True, bf16=False)
        self.assertIs(self.loader.call_args.kwargs["dtype"], self.torch.float32)
        with self.assertRaisesRegex(RuntimeError, "CUDA is unavailable"):
            self.load(device="cuda")

    def test_full_vocabulary_scoring_padding_bounds_and_ties(self):
        backend = self.load(device="cpu")
        torch = self.torch

        class Inputs(dict):
            def to(self, device):
                self.device = device
                return self

        inputs = Inputs(input_ids=torch.tensor([[1, 2]]), image_grid_thw=torch.tensor([[1, 24, 24]]))
        def prepare(**kwargs):
            padded = kwargs["images"][0]
            self.assertEqual(padded.size, (384, 384))
            self.assertEqual(padded.getpixel((0, 0)), (127, 127, 127))
            self.assertEqual(kwargs["text"], ["formatted prompt"])
            return inputs
        self.processor.side_effect = prepare
        logits = torch.full((1, 1, len(CLASS_CODES) + 1), -52.0)
        logits[0, 0, -1] = 100.0  # Unrelated token must not hide allowed categories.
        logits[0, 0, 1] = -50.0
        self.model.return_value = SimpleNamespace(logits=logits)
        with Image.new("RGB", (1, 384), "white") as image:
            self.assertEqual(backend.classify(image), CLASS_CODES["B"])
            self.assertFalse(self.model.call_args.kwargs["use_cache"])
            self.assertEqual(self.model.call_args.kwargs["logits_to_keep"], 1)
            logits[0, 0, :-1] = -52.0
            self.assertEqual(backend.classify(image), "other")
            inputs["image_grid_thw"] = torch.tensor([[1, 25, 24]])
            with self.assertRaisesRegex(RuntimeError, "384-pixel"):
                backend.classify(image)
            self.assertEqual(self.model.call_count, 2)


if __name__ == "__main__":
    unittest.main()
